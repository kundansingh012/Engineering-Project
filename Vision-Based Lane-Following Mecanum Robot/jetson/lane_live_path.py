# Live lane detection on the phone - CENTRE-PATH version (v2, 2026-10-22).
#
# Same as lane_live.py (v1, also frozen in versions/v1_corners_2026-10-22/),
# but Auto steers along a remembered centre path (centre_path.py):
#   - every control tick the lane centre seen with both lanes (or one lane on
#     a plain straight) is dropped as a breadcrumb on the floor, tracked with
#     wheel odometry;
#   - Auto steers to the breadcrumb ~45 cm ahead (pure pursuit), so it keeps
#     following the centre where the camera cannot see and does not swing
#     between the lanes;
#   - when the path runs out (a corner, lanes lost) it falls back to the v1
#     behaviour: straight on until the red box, rotate until green, ...
#
# v2.1 (same day): the path is the centre line built from the tapes' SHAPE
# (dots along each lane, shifted half a lane width at right angles to the
# tape), so it bends with curves and works from one lane; only a real
# junction (both lanes bend outward) asks Left/Right, not an unsure "?";
# a search that finds nothing asks the user instead of switching Auto off
# (CurveRecovery, centre_path.py).
# Run with ./stream.sh path
#
# Runs the Step 2-4 pipeline (blue mask + ROI -> find_tapes -> LaneLabeller ->
# LaneCentre) on every camera frame and streams the annotated view to
# http://<nano-ip>:5000, with a drive pad to move the robot by hand:
# it moves only while a pad button is held, and stops 0.3 s after the
# finger is lifted or the phone loses Wi-Fi (the Mega also stops by itself
# 0.5 s after the last message). Speeds are the keyboard drive's.
# Never drives over tape: while the no-cross box (red) has tape in it,
# forward is blocked; rotate, back and sideways still work.
#
# Junctions and corners are told apart by how the tapes bend at their far end
# (junctions_v2): a corner is never asked about - its direction is used.
# Junctions (from the stem or the side): ~1 m before, the page asks which way
# (JunctionPlan: straight to the middle, turn 90 deg by encoder). STOP or any
# pad button cancels it.
#
# Auto (Step 5): the Auto button makes it follow the lanes by itself
# (Steering: PD on the offset, slow). It stops when the lanes are lost,
# never drives over tape, asks at T junctions, and hands back after
# BLOCKED_GIVE_UP s blocked by tape elsewhere. Any pad button or STOP
# switches Auto off.
# Lanes lost in Auto (corners): forward until the box is red, rotate towards
# the last steering direction until green, repeat until the lanes are found
# (CurveRecovery in v2.1). If it was not steering, it asks which way.
# Do not run step0_keyboard_drive.py at the same time (same serial port).
#
# Buttons on the phone page:
#   Record    raw video to recordings/lanes_<time>.avi + a per-frame log
#             (.csv: mode, Xc, W, offset, tapes) to see later where it failed
#   Snapshot  saves the raw frame to snapshots/snapshot_<n>.png
#   Problem!  "it went wrong here": saves the raw frame (problem_<n>.png) and
#             the annotated one (problem_vis_<n>.png), and marks the log
#   Reset     forget W and the lane memory (after picking the robot up);
#             put it back centred with both lanes visible
#
# Usage:
#   python3 lane_live.py                               (camera 0)
#   python3 lane_live.py --source recordings/x.avi     (test on a recording)
#   python3 lane_live.py --no-drive                    (no drive pad, no serial port)
# Stop with Ctrl+C (or ./stream.sh stop).

import argparse
from collections import deque
import csv
import math
import signal
import threading
import time

import cv2
import numpy as np

import lane_lib
from lane_lib import (BLOCKED_GIVE_UP, CORNER_COMMIT_CM, FOUND_TICKS, FRAME_H, FRAME_W, FpsCounter, GUARD_COVER,
                      JUNCTION_MEMORY_CM, LANE_VX, LANE_VX_JUNCTION, LOST_STEER_SIDE, LaneCentre,
                      LaneLabeller, MAX_WZ, Mega, RECORD_FPS, SLIDE_VY, STEER_SLOWDOWN, Steering,
                      TURN_WZ, apply_roi, lane_width_cm, blue_mask, draw_centre, draw_guard, draw_junction,
                      draw_lanes, find_tapes, forward_kinematics, open_camera, read_frame, save_snapshot,
                      start_recording, stop_recording, tape_ahead)
from stream_view import StreamView
from centre_path import (CentrePath, CurveRecovery, Odometry, bird_view, centre_line, draw_path, path_side, pursuit_wz,
                         replace_path)
from obstacle import draw_obstacle, find_obstacle
from track_map import TrackMap, straight_lane_deg
from locate import Locator
from junctions_v2 import AFTER_TURN_IGNORE_CM, OPTIONS, JunctionDetectorV2, junction_hint, JunctionPlan, box_tape, draw_plan, find_bar

# stream.sh starts this in the background, where Ctrl+C (SIGINT) is ignored;
# turn it back on so "./stream.sh stop" can close a recording properly
signal.signal(signal.SIGINT, signal.default_int_handler)

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--no-drive", action="store_true", help="no drive pad and no serial port")
parser.add_argument("--no-signs", action="store_true", help="do not run the YOLO sign detector (display only)")
args = parser.parse_args()

MAPS_DIR = __import__("pathlib").Path(__file__).resolve().parent / "maps"
SHORT_SLOW_ZONES = True    # 6 Nov: slow zones only around the corner / junction, not 150 cm after it
SLOW_AFTER_SEEN_CM = 80    # junction / unsure sightings: corner speed for this much driving
CORNER_PAST_CM = 30        # corners: corner speed until this far past the bend (from the lens)
STEER_SLOW = 0.4           # 6 Nov: speed drop with steering (was lane_lib.STEER_SLOWDOWN 0.6)
JUNCTION_HINT_SLOW = True  # 5 Nov: slow to corner speed when a junction may be coming (False = off)
TRACK_MAP = True           # 4 Nov: 2D map of the track on the page (track_map.py); False = off
LOCATE_EVERY_S = 3.0       # 5 Nov: Find me tries a fit this often (~0.8 s each, background thread)
MAP_EVERY = 5              # tape added to the map every this many frames (~1 ms)
MAP_DRAW_EVERY = 15        # map panel redrawn every this many frames (~14 ms)
MAP_MAX_TURN = 0.35        # rad/s: no map update while turning faster
OBSTACLE_CHECK = True      # 4 Nov: stop for robots / feet on the floor ahead (obstacle.py); False = off
OBST_STOP_CM = 50          # no forward driving with an obstacle this close (cm from the lens)
OBST_SLOW_CM = 100         # corner speed with an obstacle this close
CORNER_LANE_STEER = False  # 3 Nov: steer by the one visible lane inside a confirmed corner (False = off)
FLAT_TAPE_SLOPE = 0.03     # tape across the box flatter than this (rows per column, ~2 deg): ask which way
POST_TURN_CM = 40          # (4 Nov) after a junction turn, for this much driving:
POST_TURN_WZ = 0.2         #   turn at most this much (rad/s)
POST_TURN_VY = 0.08        #   and slide sideways (m/s) towards the centre line instead
POST_TURN_SLIDE_GAIN = 0.004   # m/s per cm the target is to the side
EDGE_MEMORY_CM = 50        # (4 Nov) a corner / T / junction reading is remembered for this much driving
EDGE_MIN_CM = 30           # ...and used only while still at least this far ahead
EDGE_TRUST_GAP_CM = 20     # ...and only if this much nearer than the junction's own reading
TRUSTED_PATH_CM = 100      # junction questions only if a lane path was in view within this much driving
AWAY_STRAIGHT_CM = 25      # after turning away from a lane: straight on this far before steering again
CORNER_SPEED_CM = 20       # default of the page's corner speed slider (4 Nov: 15 -> 20, user; 30 Oct: 20 was too fast)
SPEED_CM = 35              # default of the page's speed slider (4 Nov: 15 -> 35, user)

ref_row = lane_lib.REF_ROW
centre_x = lane_lib.CENTRE_X
MASK_W, MASK_H = 160, 120          # lane-image inset, bottom-right of the view

# Drive pad -> robot velocity (vx m/s, vy m/s, wz rad/s), same as step0_keyboard_drive.py
DRIVE = {
    "fwd":   ( 0.15,  0.00,  0.00),
    "back":  (-0.15,  0.00,  0.00),
    "left":  ( 0.00,  0.10,  0.00),
    "right": ( 0.00, -0.10,  0.00),
    "rotl":  ( 0.00,  0.00,  0.60),
    "rotr":  ( 0.00,  0.00, -0.60),
}
SEND_PERIOD = 0.1                  # s between messages to the Mega (its timeout is 0.5 s)
LANES_FOUND_PX = 150               # after a turn / search: both lanes with |offset| below this = found
STEM_UPGRADE_MAX_YAW_DEG = 20      # a side-T plan becomes a stem T only for a bar about square ahead


def annotate(frame, lanes, tapes, left, right, labeller, centre, cover, junction, fps, recording_s):
    vis = draw_lanes(frame, tapes, left, right, labeller, ref_row)
    vis = draw_centre(vis, centre, ref_row, centre_x)
    vis = draw_path(vis, path, odo, target, centre.w)
    vis = draw_plan(vis, plan, odo)
    vis = draw_guard(vis, cover)
    vis = draw_junction(vis, junction)
    if OBSTACLE_CHECK:
        vis = draw_obstacle(vis, obstacle_cm, obstacle_odd if obstacle_cm is not None else None)

    # small lane image (what the code "sees") in the corner
    inset = cv2.cvtColor(cv2.resize(lanes, (MASK_W, MASK_H)), cv2.COLOR_GRAY2BGR)
    cv2.rectangle(inset, (0, 0), (MASK_W - 1, MASK_H - 1), (0, 255, 255), 1)
    vis[FRAME_H - MASK_H:, FRAME_W - MASK_W:] = inset

    cv2.putText(vis, f"FPS {fps:.0f}", (10, FRAME_H - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    if recording_s is not None:
        cv2.circle(vis, (FRAME_W - 30, 25), 10, (0, 0, 255), -1)
        cv2.putText(vis, f"REC {recording_s:.0f} s", (FRAME_W - 150, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return vis


def flat_tape_side(lanes):
    """Tape across the guard box: "right" if its right end is further away (it runs off to
    the right), "left" if its left end is, None if it is level within FLAT_TAPE_SLOPE."""

    from lane_lib import GUARD_LEFT, GUARD_RIGHT, GUARD_TOP
    box = lanes[GUARD_TOP:, GUARD_LEFT:GUARD_RIGHT] > 0
    cols = np.flatnonzero(box.any(axis=0))
    if len(cols) < 10:
        return None
    rows = np.array([np.flatnonzero(box[:, c]).mean() for c in cols])
    slope = np.polyfit(cols, rows, 1)[0]                  # rows per column; row up = further
    if abs(slope) < FLAT_TAPE_SLOPE:
        return None
    return "right" if slope < 0 else "left"


if __name__ == "__main__":

    cap = open_camera(args.source)
    fps_counter = FpsCounter()
    labeller = LaneLabeller()
    centre = LaneCentre()
    junction = JunctionDetectorV2()     # also T junctions seen from the side (junctions_v2.py)
    signs = None                        # Step 7: YOLO signs, ONLY drawn on the page - no decisions
    if not args.no_signs:
        try:
            from sign_trt import SignThread, draw_signs
            signs = SignThread()
        except Exception as e:
            print("Signs off:", e)

    mega = None
    drive_note = ""
    if not args.no_drive:
        try:
            mega = Mega()
        except Exception as e:          # port missing or used by step0_keyboard_drive.py
            drive_note = "  (no driving: %s)" % e
            print("Drive pad off:", e)

    buttons = ["Record", "Snapshot", "Problem!", "Reset"] + (["Auto"] if mega is not None else []) + ["Not junction"]
    if TRACK_MAP and mega is not None:
        buttons += ["Map on/off", "Save map", "Load map", "Find me", "Clear map"]
    sliders = [("speed", "Speed cm/s", 5, 55, 1, SPEED_CM),        # 6 Nov: max 40 -> 55 (motors top ~58 cm/s)
               ("corner", "Corner speed cm/s", 5, 35, 1, CORNER_SPEED_CM)] if mega is not None else []   # max 25 -> 35
    server = StreamView(buttons, title="Lane detection - live", drive=mega is not None, sliders=sliders)
    server.start()
    next_send = 0.0
    last_tick = time.time()
    driving = None
    since_junction_cm = None           # driven since a junction (lanes bend outward) was spotted; None = none
    since_corner_cm = None             # driven since a corner was spotted; None = none
    junction_kind = junction_cm = None
    corner_side = None                 # "left" / "right": the way the remembered corner turns
    corner_left_cm = None              # estimated distance still to go to that corner (odometry)
    since_unsure_cm = None             # driven since lanes were seen ending early ("?"): slow down
    asking = False                     # "which way?" is on the page
    halts_seen = server.halts
    auto = False                       # following the lanes by itself
    steering = Steering()
    corner_steer = Steering()          # lane-offset steering used only inside a confirmed corner (3 Nov)
    corner_steer_used = False
    blocked_time = 0.0                 # s blocked by tape in Auto (not at a junction)
    recovery = None                    # CurveRecovery while searching (path ran out) in Auto
    both_ticks = 0                     # control ticks in a row with both lanes seen near the centre
    odo = Odometry()                   # robot pose from the wheel encoders
    path = CentrePath()                # breadcrumbs of the lane centre (world frame)
    target = None                      # breadcrumb Auto steers to (robot frame), or None
    last_target = None                 # the last target seen (which way the path was bending)
    plan = None                        # JunctionPlan: a junction ahead and what to do there
    ignore_junctions_until = 0.0       # odometry distance (cm) before a new junction may be planned
    ignore_kind = None                 # ...of this kind only (after Not junction); None = any kind
    notjunction_log = None             # csv of "Not junction" examples
    last_side = None                   # "left" / "right": the way it was last steering
    post_turn_at = None                # odometry cm where the last junction turn ended
    edge_seen_raw = []                 # (odometry cm, distance) of recent corner / T / junction readings
    edge_seen = []                     # ...their distances now (brought closer by odometry)
    last_path_cm = None                # odometry distance when a lane path was last in view
    away_side = None                   # "left" / "right": lane it just turned away from (red box)
    away_cm = 0.0                      # driven straight since turning away from it

    writer = record_path = log_file = log = None
    record_frames = 0
    record_start = 0.0
    problems = 0
    frame_index = 0
    bev = None                         # bird's-eye panel (display only)
    tmap = TrackMap()                  # 2D map of the track (display only, 4 Nov)
    map_panel = None
    mapping = False                    # the map grows only while this is on (Map on/off button)
    tracking = False                   # the robot's pose on a loaded map is kept (after Find me)
    locator = None                     # Locator while "Find me" is searching
    locate_job = None                  # its background fit
    next_locate = 0.0
    obstacle_recent = deque(maxlen=5)  # last obstacle checks (cm or None)
    obstacle_cm = None                 # obstacle straight ahead (cm from the lens), confirmed
    obstacle_odd = None                # its "not floor" pixels, for drawing

    print("Lane detection running. Ctrl+C to stop.")

    try:
        while True:

            frame = read_frame(cap)

            if frame is None:
                print("End of video")
                break

            fps = fps_counter.tick()
            frame_index += 1
            problem_now = False

            # ---------------- Steps 2, 3, 4 ----------------
            mask = blue_mask(frame)                  # shared by the lanes and the junction detector
            lanes = apply_roi(mask)
            tapes = find_tapes(lanes, ref_row)
            left, right = labeller.update(tapes)
            xc = centre.update(left, right)
            cover = tape_ahead(lanes)
            blocked = cover >= GUARD_COVER
            if frame_index % 2 == 0:                 # every 2nd frame is enough (~26 ms)
                junction_kind, junction_cm = junction.update(frame, mask)
                if OBSTACLE_CHECK:
                    # (4 Nov) robots / feet / bags on the floor straight ahead (obstacle.py);
                    # reported once 3 of the last 5 checks agree, the nearest of them
                    cm_seen, obstacle_odd = find_obstacle(frame, mask)
                    obstacle_recent.append(cm_seen)
                    hits = [c for c in obstacle_recent if c is not None]
                    obstacle_cm = min(hits) if len(hits) >= 3 else None

            recording_s = time.time() - record_start if writer is not None else None
            vis = annotate(frame, lanes, tapes, left, right, labeller, centre, cover, junction, fps, recording_s)

            # ---------------- Buttons ----------------
            for name in server.pressed():
                if name == "Record":
                    if writer is None:
                        writer, record_path = start_recording("lanes")
                        record_frames = 0
                        record_start = time.time()
                        log_file = open(str(record_path.with_suffix(".csv")), "w")
                        log = csv.writer(log_file)
                        log.writerow(["frame", "t", "mode", "xc", "w", "offset", "xl", "xr", "tapes", "guard",
                                      "drive", "junction", "junction_cm", "path_points", "target_x", "target_y",
                                      "pose_x", "pose_y", "pose_deg", "problem"])
                        server.status["message"] = "Recording " + record_path.name
                    else:
                        stop_recording(writer, record_path, record_frames)
                        log_file.close()
                        server.status["message"] = "Saved {} + .csv ({:.0f} s)".format(
                            record_path.name, record_frames / RECORD_FPS)
                        writer = log_file = log = None

                elif name == "Snapshot":
                    saved = save_snapshot(frame)
                    print("Saved", saved)
                    server.status["message"] = "Saved " + saved.name

                elif name == "Problem!":
                    problems += 1
                    problem_now = True
                    raw = save_snapshot(frame, "problem")
                    save_snapshot(vis, "problem_vis")
                    print("Problem marked:", raw)
                    server.status["message"] = "Problem marked: " + raw.name

                elif name == "Not junction":
                    # an example for tuning the junction rules later, and cancel a wrong junction question
                    raw = save_snapshot(frame, "notjunction")
                    save_snapshot(vis, "notjunction_vis")
                    if notjunction_log is None:
                        notjunction_log = open(str(raw.parent / "notjunction.csv"), "a")
                    notjunction_log.write("%s,%s,%s,%s,%s\n" % (raw.name, time.strftime("%Y-%m-%d %H:%M:%S"),
                                                                junction_kind or "", "" if junction_cm is None
                                                                else "%.0f" % junction_cm, centre.mode))
                    notjunction_log.flush()
                    msg = "Saved " + raw.name + " (not a junction)"
                    if plan is not None and plan.state in ("APPROACH", "WAIT"):
                        # only the SAME kind is ignored: run 29 Oct 13:58 cancelled a false
                        # T-left and then drove past a real T-right seen 60 cm later
                        ignore_junctions_until = odo.distance_cm + JUNCTION_MEMORY_CM
                        ignore_kind = plan.kind
                        plan = None
                        server.ask(None)
                        since_junction_cm = None
                        msg += " - question cancelled"
                    server.status["message"] = msg
                    print(msg)

                elif name == "Auto":
                    auto = not auto
                    steering.reset()
                    recovery = None
                    plan = None
                    server.ask(None)
                    last_side = None
                    path.clear()
                    blocked_time = 0.0
                    away_side = None
                    server.status["message"] = "AUTO ON - lane following" if auto else "AUTO OFF - manual"
                    print(server.status["message"])

                elif name == "Save map":
                    MAPS_DIR.mkdir(exist_ok=True)
                    saved = MAPS_DIR / time.strftime("map_%Y%m%d_%H%M%S")
                    tmap.save(saved)                                   # .png + .npz (for Load map)
                    cv2.imwrite(str(saved) + "_view.png", tmap.draw(*(tmap.pose or (0.0, 0.0, 0.0)), size=800))
                    server.status["message"] = "Saved " + saved.name + " (.png + .npz)"
                    print("Saved", saved)

                elif name == "Load map":
                    # (5 Nov) the newest saved map; the robot must be on that map's START SPOT, facing
                    # the way it faced when that map was started (the cross on the map)
                    saved = sorted(MAPS_DIR.glob("map_*.npz"))
                    if not saved:
                        server.status["message"] = "No saved map (.npz) yet"
                    else:
                        try:
                            tmap.load(saved[-1])
                            map_panel = None
                            server.status["message"] = ("Loaded %s - robot must be on the START SPOT facing the "
                                                        "start direction; press Map on/off" % saved[-1].name)
                        except Exception as e:
                            server.status["message"] = "Load map failed: %s" % e
                    print(server.status["message"])

                elif name == "Map on/off":
                    # (5 Nov) the map only grows while it is switched on (user: not while the robot is
                    # carried / driven outside the lanes). Off and on again carries on the same map.
                    mapping = not mapping
                    map_panel = None
                    server.status["message"] = "MAP ON - drawing the track" if mapping else "MAP OFF - paused"
                    print(server.status["message"])

                elif name == "Find me":
                    # (5 Nov) find the robot on the loaded map from what it sees - no start spot needed.
                    # Drive on in Auto; it needs ~6 m with a corner or junction (the squares look alike).
                    if getattr(tmap, "box", None) is None or not tmap.path:
                        server.status["message"] = "Load a saved map first"
                    else:
                        locator = Locator(tmap)
                        tracking = False
                        tmap.pose = tmap.last_odo = None
                        server.status["message"] = "FINDING the robot on the map - keep driving (Auto)"
                    print(server.status["message"])

                elif name == "Clear map":
                    tmap.clear()
                    server.status["message"] = "Saved map cleared"

                elif name == "Reset":
                    path.clear()
                    labeller.reset()
                    centre.reset_width()
                    server.status["message"] = "Reset: W and lane memory cleared"

            # ---------------- Recording + log ----------------
            if writer is not None:
                writer.write(frame)
                log.writerow([record_frames, "%.2f" % (time.time() - record_start), centre.mode,
                              "" if xc is None else "%.0f" % xc,
                              "" if centre.w is None else "%.0f" % centre.w,
                              "" if xc is None else "%.0f" % (xc - centre_x),
                              "" if left is None else "%.0f" % left["x_ref"],
                              "" if right is None else "%.0f" % right["x_ref"],
                              len(tapes), "%.2f" % cover, driving or "", junction_kind or "",
                              "" if junction_cm is None else "%.0f" % junction_cm, len(path.points),
                              "" if target is None else "%.0f" % target[0], "" if target is None else "%.0f" % target[1],
                              "%.0f" % odo.x, "%.0f" % odo.y, "%.0f" % math.degrees(odo.th), 1 if problem_now else 0])
                record_frames += 1

            # ---------------- Drive pad / T turn -> Mega ----------------
            if mega is not None and time.time() >= next_send:
                now = time.time()
                next_send = now + SEND_PERIOD
                dt, last_tick = now - last_tick, now

                # odometry: how far since the junction was last spotted
                moved_cm = forward_kinematics(mega.measured)[0] * dt * 100
                # remember what was seen ahead for JUNCTION_MEMORY_CM of driving (it leaves the view)
                def remembered(cm):
                    if cm is None:
                        return None
                    cm += abs(moved_cm)
                    return cm if cm <= JUNCTION_MEMORY_CM else None
                since_junction_cm = remembered(since_junction_cm)
                since_corner_cm = remembered(since_corner_cm)
                since_unsure_cm = remembered(since_unsure_cm)
                if since_corner_cm is None:
                    corner_side = corner_left_cm = None
                elif corner_left_cm is not None:
                    corner_left_cm -= max(moved_cm, 0.0)
                if junction_kind in ("junction", "T-left", "T-right"):
                    since_junction_cm, since_corner_cm, corner_side = 0.0, None, None
                elif junction_kind in ("corner-left", "corner-right"):
                    since_corner_cm, corner_side, since_junction_cm = 0.0, junction_kind.split("-")[1], None
                    corner_left_cm = junction_cm
                elif junction_kind == "?":
                    since_unsure_cm = 0.0
                if JUNCTION_HINT_SLOW and junction_hint(getattr(junction, "raw_kind", None), junction.info):
                    since_unsure_cm = 0.0                # (5 Nov) slow to corner speed early (junction_hint)
                # (4 Nov) recent "something ends here" readings (corner / T / junction), each brought
                # closer by odometry, for the start distance of a junction plan (EDGE_MEMORY_CM)
                edge_seen = [(kind, cm - (odo.distance_cm - at)) for at, kind, cm in edge_seen_raw
                             if odo.distance_cm - at <= EDGE_MEMORY_CM]
                edge_seen_raw = [e for e in edge_seen_raw if odo.distance_cm - e[0] <= EDGE_MEMORY_CM]
                if junction_kind in ("junction", "T-left", "T-right", "corner-left", "corner-right") and junction_cm:
                    edge_seen_raw.append((odo.distance_cm, junction_kind, junction_cm))

                # odometry and the path: the centre line from the tapes' shape (v2.1), shifted
                # half a lane width at right angles to the tape - right on curves, also from one
                # lane. At a junction the old (straight) path is kept: drive up to the red box.
                odo.update(mega.measured, dt)
                if TRACK_MAP and locator is not None:
                    # (5 Nov) Find me: collect what is seen and fit it onto the loaded map (locate.py),
                    # one fit every LOCATE_EVERY_S in a background thread (~0.8 s each)
                    locator.note_pose(odo.x, odo.y)
                    if frame_index % 2 == 0:
                        lane_deg = straight_lane_deg(junction.info, centre.w)
                        if lane_deg is not None:
                            locator.scan.note_lane(odo.th, lane_deg)
                    if frame_index % MAP_EVERY == 0:
                        locator.scan.add(mask, odo.x, odo.y, odo.th)
                    if locate_job is None and time.time() >= next_locate:
                        next_locate = time.time() + LOCATE_EVERY_S
                        pose_now = (odo.x, odo.y, odo.th)
                        locate_job = threading.Thread(target=locator.attempt, args=(tmap,) + pose_now, daemon=True)
                        locate_job.start()
                    if locate_job is not None and not locate_job.is_alive():
                        locate_job = None
                        if locator.located is not None:
                            tmap.pose = locator.to_map(odo.x, odo.y, odo.th)
                            tmap.last_odo = (odo.x, odo.y, odo.th)
                            tracking = True
                            map_panel = None
                            server.status["message"] = "LOCATED on the map (%.0f %% of the recent path on its roads)" % (
                                locator.on_road * 100)
                            print(server.status["message"])
                            locator = None
                if TRACK_MAP and (mapping or tracking):
                    # (4 Nov) 2D map: tape placed on a world grid at the odometry pose (track_map.py)
                    # (5 Nov) the map keeps its own pose (odometry moves + right-angle heading snaps);
                    # tape is added only while mapping, the pose is kept while tracking (after Find me)
                    map_pose = tmap.follow(odo.x, odo.y, odo.th)
                    tmap.trail(map_pose[0], map_pose[1])
                    if frame_index % MAP_EVERY == 0:
                        lane_deg = straight_lane_deg(junction.info, centre.w)
                        if lane_deg is not None:
                            tmap.snap(lane_deg)
                        if mapping and abs(forward_kinematics(mega.measured)[2]) < MAP_MAX_TURN:
                            tmap.add(mask, *tmap.pose)
                path.prune(odo)
                if plan is None:                         # v2.2: no freeze after junction-like views
                    line = centre_line(junction.info, centre.w, [odo.to_robot(*q) for q in path.points])
                    if line:
                        replace_path(path, odo, line)
                target = path.target(odo)
                if target is not None:
                    last_target = target
                    last_path_cm = odo.distance_cm

                speed = server.settings.get("speed", SPEED_CM) / 100.0     # m/s, from the page slider
                # near corners / junctions / searches: 2/3 of it, but never above the page's
                # corner speed (run 30 Oct 17:25 at slider 30: 20 cm/s into a left corner, turned
                # too late and left the track; the good runs were at 10 cm/s there)
                near_speed = min(speed * 2 / 3, server.settings.get("corner", CORNER_SPEED_CM) / 100.0)
                pad = server.drive_command()
                stop_pressed = server.halts != halts_seen
                halts_seen = server.halts
                vx = vy = wz = 0.0

                if (pad is not None or stop_pressed) and auto:
                    auto = False                         # any pad button = take over
                    recovery = None
                    away_side = None
                    if plan is not None:
                        plan = None
                        server.ask(None)
                    server.status["message"] = "AUTO OFF - manual"
                    print(server.status["message"])

                # lanes found again (end of a turn / search): BOTH lanes, near the centre,
                # FOUND_TICKS ticks in a row - one lane alone is not trusted (corners)
                both_now = centre.mode == "BOTH" and xc is not None and abs(xc - centre_x) < LANES_FOUND_PX
                both_ticks = both_ticks + 1 if both_now else 0
                found = both_ticks >= FOUND_TICKS

                # (2 Nov) only ask about a junction when the lanes are trusted: lane width learned,
                # a lane path in view within the last TRUSTED_PATH_CM, and not searching, asking or
                # turning away from a lane. At home a wall ~1 m away looked like a T's crossing bar
                # and it asked while LEARN_W / LOST (notjunction_117-122). On all recordings this
                # keeps 228 of 239 junction calls; most of the 11 dropped are the 23 Oct 16:17 wall run.
                lanes_trusted = (centre.w is not None and recovery is None and not asking and away_side is None
                                 and last_path_cm is not None
                                 and odo.distance_cm - last_path_cm <= TRUSTED_PATH_CM)

                if asking:
                    # "Lanes lost - which way?" (a search that found nothing)
                    for choice in server.choices():
                        # (3 Nov) forget the old path: run 2 Nov 23:32 kept a target 45 cm ahead,
                        # past the tape, which cancelled this search at once ("Lane in view again")
                        # and asked again - Left -> left, right, same question, for 10 s
                        path.clear()
                        recovery = CurveRecovery(choice.lower(), vx=near_speed)
                        driving = recovery.describe()
                        asking = False
                        server.ask(None)
                        print("Lanes lost: going", choice)
                    if asking and (pad is not None or stop_pressed):
                        asking = False                   # driving by hand instead
                        server.ask(None)

                elif auto and plan is None and junction_kind in OPTIONS and lanes_trusted and (
                        odo.distance_cm >= ignore_junctions_until
                        or (ignore_kind is not None and junction_kind != ignore_kind)):
                    # a junction ~1 m ahead: ask now, without stopping (junctions_v2.JunctionPlan)
                    # (4 Nov) a + junction was first called corner-left at 93 cm and T-right at 79 cm, then
                    # "junction" at 110 cm - that distance was the lanes AFTER the crossing, so the middle
                    # went ~50 cm too far and the robot drove across it (run 4 Nov 17:25, 36.4-38.1 s).
                    # Start from the nearest recent edge reading if it is clearly nearer.
                    start_cm = junction_cm
                    ahead_edges = [c for kind, c in edge_seen if c > EDGE_MIN_CM and kind != junction_kind]
                    # the most recent one of ANOTHER kind (the same kind is this call itself); older,
                    # further readings drift (run 4 Nov 17:07, 53 s)
                    if ahead_edges and ahead_edges[-1] < junction_cm - EDGE_TRUST_GAP_CM:
                        start_cm = ahead_edges[-1]
                        print("Junction plan: using the nearer edge seen %.0f cm ahead, not %.0f cm" % (start_cm, junction_cm))
                    plan = JunctionPlan(junction_kind, start_cm, odo, lane_width_cm(centre.w))
                    recovery = None
                    names = {"junction": "Junction", "T-left": "Opening on the left", "T-right": "Opening on the right"}
                    server.ask("%s ahead - which way?" % names[junction_kind], plan.options)
                    driving = plan.describe(odo)
                    print("Junction plan:", plan.describe(odo))

                elif auto and plan is not None:
                    for choice in server.choices():
                        plan.choose(choice)
                        server.ask(None)
                        print("Junction: going", choice)
                    if plan.see_more_openings(junction_kind):
                        server.ask("Junction (+) - which way?", plan.options)
                        print("Junction plan: the other side opens too - a +, Left / Straight / Right")
                    if junction_kind == plan.kind and junction_cm is not None and plan.state == "APPROACH":
                        plan.refresh(junction_cm, odo)           # closer = more accurate
                    if plan.kind in ("T-left", "T-right") and centre.mode == "LOST":
                        # at a side opening the other lane carries on past it; with both lanes
                        # gone and a crossing bar square ahead, it is a T seen from the stem after
                        # all (run 16:11: bar at 5 deg, LOST for seconds). Not on a brief HOLD or a
                        # slanted "bar": run 18:05 took a lane seen at 57 deg inside a real side
                        # opening for a bar, re-aimed 46 deg and left the track.
                        bar = find_bar(junction.info, centre.w)
                        if bar is not None and abs(math.degrees(bar[0])) <= STEM_UPGRADE_MAX_YAW_DEG:
                            plan.become_stem_t()
                            print("Junction plan: a T seen from the stem after all - using its crossing bar")
                    if plan.kind == "junction":
                        bar = find_bar(junction.info, centre.w)  # a T's crossing bar: the true direction
                        if bar is not None:
                            plan.see_bar(bar[0], bar[1], odo)
                            if plan.choice is None and server.status["ask"] != plan.options:
                                server.ask("T junction (no straight on) - which way?", plan.options)
                                print("Junction plan: crossing bar ahead - a T from the stem, Left / Right only")
                    # only tape ACROSS the box means "at the junction"; a lane at one side of the
                    # box means the robot drifted: slide away from it and keep going (3 Nov: back to
                    # the slide - the 2 Nov rotate-away turned 45 deg on uni straights)
                    tape = box_tape(lanes) if blocked else None
                    side_lane = tape if tape in ("left", "right") else None
                    vx, vy, wz = plan.step(odo, dt, blocked and side_lane is None, near_speed)
                    if side_lane is not None and plan.state in ("APPROACH", "TO_MIDDLE", "STRAIGHT"):
                        vx = 0.0                                 # never drive over tape
                        vy = -SLIDE_VY if side_lane == "left" else SLIDE_VY
                    plan.note_creep(math.hypot(*forward_kinematics(mega.measured)[:2]) * dt * 100)
                    driving = plan.describe(odo)
                    if plan.state == "WAIT":
                        driving += " - waiting for your answer"
                        if server.status["ask"] != plan.options:      # e.g. "Straight" at a T: ask again
                            server.ask("Can't go straight here - which way?" if plan.options == ["Left", "Right"]
                                       else "Junction - which way?", plan.options)
                    if plan.state == "DONE":
                        msg = "Junction: %s done" % plan.choice
                        print(msg)
                        server.status["message"] = msg
                        if plan.choice in ("Left", "Right"):
                            post_turn_at = odo.distance_cm       # (4 Nov) see POST_TURN_CM
                            path.clear()                         # odometry drifts while rotating
                            steering.reset()
                            labeller.reset()
                            ignore_junctions_until = odo.distance_cm + AFTER_TURN_IGNORE_CM
                            ignore_kind = None
                        else:
                            # straight on: do not ask about the same junction again until past it
                            ignore_junctions_until = odo.distance_cm + max(plan.to_middle_cm(odo), 0) + 40
                            ignore_kind = None
                        since_junction_cm = None
                        plan = None

                elif auto:
                    if recovery is not None:
                        # no tape in view: forward until red, rotate until green, ... (agreed plan)
                        # v2.2: as soon as a lane is in view again (a path exists), follow it -
                        # (3 Nov) but not while the box is red: that path runs over the tape
                        if target is not None and not blocked:
                            recovery = None
                            steering.reset()
                            driving = "Lane in view again - following the path"
                            print(driving)
                        else:
                            vx, vy, wz = recovery.step(mega.measured, dt, blocked, found)
                            driving = recovery.describe()
                            if recovery.state == "DONE":
                                server.status["message"] = "Lanes found again - following"
                                print(server.status["message"])
                                recovery = None
                                steering.reset()
                                since_corner_cm = corner_side = corner_left_cm = None   # that corner is done
                                path.clear()             # odometry drifts while rotating: start afresh
                            elif recovery.state == "GAVE_UP":
                                # v2.1: Auto stays on - stop and ask instead of switching off
                                print("Search gave up (%s): asking which way" % recovery.reason)
                                recovery = None
                                asking = True
                                server.ask("Lanes lost - which way?", ["Left", "Right"])

                    elif away_side is not None and not blocked:
                        # (2 Nov) just turned away from a lane and the box is green: straight on,
                        # no steering, until both lanes are back near the centre or AWAY_STRAIGHT_CM.
                        # Steering by the one tape in view turned it back into the same tape: after
                        # the turn that tape slides to the other side of the image and is taken for
                        # the other lane (notjunction_vis_122). Red again -> turn away again (below).
                        blocked_time = 0.0
                        away_cm += abs(moved_cm)
                        if found or away_cm >= AWAY_STRAIGHT_CM:
                            away_side = None
                            steering.reset()
                            driving = "Straight on done - following again"
                        else:
                            vx = near_speed
                            driving = "Turned away from the %s lane - straight on (%.0f cm)" % (away_side, away_cm)

                    elif target is None and centre.mode != "BOTH" and away_side is None:
                        # no path left in front, and not both lanes: search. Which way: where the
                        # path was bending, else a seen corner, else the last steering
                        steering.reset()
                        side = path_side(last_target) or corner_side or last_side
                        if side is not None:
                            recovery = CurveRecovery(side, vx=near_speed)
                            driving = recovery.describe()
                            print("Path ended: searching %s" % side)
                        elif not asking:
                            asking = True
                            server.ask("Lanes lost - which way?", ["Left", "Right"])
                            print("Lanes lost: asking which way")

                    elif (away_side is None and corner_side is not None and centre.mode != "BOTH" and target is None
                          and (corner_left_cm is None or corner_left_cm <= CORNER_COMMIT_CM)):
                        # close to a corner and the path has run out: straight on until the tape, then turn
                        steering.reset()
                        recovery = CurveRecovery(corner_side, vx=near_speed)
                        driving = recovery.describe()
                        print("Corner %s: straight on until the tape, then turning" % corner_side)

                    else:
                        if SHORT_SLOW_ZONES:
                            # (6 Nov) slow only while the thing is still ahead or just seen: run 5 Nov 18:09
                            # spent 70 % of lane following at corner speed (slow for 150 cm after EVERY
                            # sighting, also after passing it). Corner: until CORNER_PAST_CM past its bend.
                            ahead = ((since_junction_cm is not None and since_junction_cm < SLOW_AFTER_SEEN_CM)
                                     or (since_unsure_cm is not None and since_unsure_cm < SLOW_AFTER_SEEN_CM)
                                     or (since_corner_cm is not None and corner_left_cm is not None
                                         and corner_left_cm > -CORNER_PAST_CM))
                        else:
                            ahead = since_junction_cm is not None or since_corner_cm is not None or since_unsure_cm is not None
                        vx_max = near_speed if ahead else speed
                        if target is not None:
                            # follow the remembered centre path (pure pursuit)
                            steer = float(np.clip(-pursuit_wz(target, vx_max) / MAX_WZ, -1.0, 1.0))  # + = right
                            vx = vx_max * (1.0 - STEER_SLOW * abs(steer))
                            wz = pursuit_wz(target, vx)
                            if post_turn_at is not None and odo.distance_cm - post_turn_at < POST_TURN_CM:
                                # (4 Nov) just after a junction turn: the heading is already right, so
                                # get to the new centre line by sliding (mecanum), and turn only a little.
                                # Run 4 Nov 18:29, 48.8 s: it ended a lane's width to one side and the
                                # path steering turned it another ~20 deg, off the track.
                                vy = float(np.clip(target[1] * POST_TURN_SLIDE_GAIN, -POST_TURN_VY, POST_TURN_VY))
                                wz = float(np.clip(wz, -POST_TURN_WZ, POST_TURN_WZ))
                                steer = float(np.clip(-wz / MAX_WZ, -1.0, 1.0))
                            driving = "PATH steer %+.2f (%d pts, target %.0f cm)" % (steer, len(path.points),
                                                                                   math.hypot(*target))
                        elif xc is not None:
                            # no path yet (just started): steer by the lane offset, as in v1
                            vx, wz = steering.step(xc - centre_x, dt, vx_max)
                            steer = steering.steer
                            driving = "AUTO steer %+.2f" % steer
                        else:
                            steer = 0.0                  # turning away from a lane, nothing to steer by
                            driving = 'AUTO'
                        # (3 Nov) in a confirmed corner with only one lane in view, also steer by that
                        # lane's offset (v1 Steering: PD on Xc - CENTRE_X, Xc = outer lane -+ W/2). It adapts
                        # to the corner: a tight corner pulls the lane across fast = turns harder. Only
                        # towards the corner side, and only if stronger than the path steering. Run
                        # 3 Nov 12:24: the path turned 0.02-0.08 rad/s for 5-7 s while the inner lane was
                        # gone and the robot drifted to the outside of both left corners.
                        # Switch off: CORNER_LANE_STEER = False (backup before_corner_lane_steer_2026-11-03).
                        if (CORNER_LANE_STEER and corner_side is not None and xc is not None
                                and centre.mode in ("LEFT", "RIGHT", "HOLD")):
                            _, wz_lane = corner_steer.step(xc - centre_x, dt, vx_max)
                            towards = 1.0 if corner_side == "left" else -1.0          # wz > 0 turns left
                            if wz_lane * towards > wz * towards:
                                wz = wz_lane
                                steer = float(np.clip(-wz / MAX_WZ, -1.0, 1.0))
                                vx = vx_max * (1.0 - STEER_SLOWDOWN * abs(steer))
                                driving += " (corner %s: lane steer %+.2f)" % (corner_side, steer)
                                corner_steer_used = True
                        else:
                            corner_steer.reset()
                        if corner_steer_used and found:
                            # both lanes back and centred: that corner is done
                            corner_steer_used = False
                            corner_side = corner_left_cm = since_corner_cm = None
                            corner_steer.reset()
                        if abs(steer) > LOST_STEER_SIDE:
                            last_side = "right" if steer > 0 else "left"
                        if blocked and box_tape(lanes) in ("left", "right") and target is not None and lanes_trusted:
                            # (3 Nov) a lane at one side of the box while following a trusted path (the uni
                            # case): the old rule - slide away sideways (mecanum), KEEP steering along the
                            # path, no forward. Run 3 Nov 10:59 with rotate-away instead: 45 deg turns on a
                            # straight (the box is the full image width) and a two-step staircase in a corner.
                            away = box_tape(lanes)
                            vx = 0.0
                            vy = -SLIDE_VY if away == "left" else SLIDE_VY      # vy > 0 moves left
                            driving += " (lane at %s, sliding %s)" % (away, "right" if away == "left" else "left")
                            blocked_time = 0.0
                        elif blocked and box_tape(lanes) in ("left", "right"):
                            # confused (no trusted path: W not learned, lost, ...) - the 2 Nov home rule:
                            # a lane at one side of the box (robot pointing into it): never drive over
                            # it - rotate away from it until the box is green, then forward again; red
                            # again -> rotate again, until parallel to the lanes (2 Nov: replaces the
                            # 6 cm/s sideways slide, which kept the robot pointing at the tape)
                            away = box_tape(lanes)       # also a diagonal lane (v2.3)
                            vx = vy = 0.0
                            wz = -TURN_WZ if away == "left" else TURN_WZ        # wz > 0 turns left
                            driving += " (lane at %s, turning %s)" % (away, "right" if away == "left" else "left")
                            if away_side is None:
                                path.clear()             # odometry drifts while rotating: start afresh
                            away_side, away_cm = away, 0.0
                            blocked_time += dt
                            if blocked_time > BLOCKED_GIVE_UP:
                                auto = False
                                vx = vy = wz = 0.0
                                server.status["message"] = "AUTO OFF: blocked by tape %.0f s - drive by hand" % blocked_time
                                print(server.status["message"])
                        elif blocked and corner_side is None and abs(steer) <= 0.05:
                            # (3 Nov) tape across the box, no corner seen and not steering (confused,
                            # run 2 Nov 23:32): the agreed strategy - rotate until green, forward,
                            # repeat (CurveRecovery), turning towards where the tape runs off (the
                            # smaller turn to end up parallel to it); ask only if it is dead flat
                            side = flat_tape_side(lanes) or last_side
                            vx = wz = 0.0
                            if side is not None:
                                path.clear()             # the old path runs over this tape
                                steering.reset()
                                recovery = CurveRecovery(side, vx=near_speed)
                                driving = "Tape across, turning %s until green - " % side + recovery.describe()
                                print(driving)
                            elif not asking:
                                asking = True
                                server.ask("Tape ahead - which way?", ["Left", "Right"])
                        elif blocked:
                            # never drive over tape: turn in place, steadily, towards the corner
                            # if one was seen, else the way it is steering / last steered
                            side = corner_side or ("right" if steer > 0.05 else
                                                   "left" if steer < -0.05 else last_side)
                            vx = 0.0
                            if side is None:
                                wz = 0.0
                                if not asking:
                                    asking = True
                                    server.ask("Tape ahead - which way?", ["Left", "Right"])
                            else:
                                wz = (-1.0 if side == "right" else 1.0) * TURN_WZ
                            driving += " (tape ahead, turning %s)" % (side or "?")
                            blocked_time += dt
                            if blocked_time > BLOCKED_GIVE_UP:
                                auto = False
                                vx = vy = wz = 0.0
                                server.status["message"] = "AUTO OFF: blocked by tape %.0f s - drive by hand" % blocked_time
                                print(server.status["message"])
                        else:
                            blocked_time = 0.0

                else:
                    driving = pad
                    vx, vy, wz = DRIVE.get(pad, (0.0, 0.0, 0.0))
                    if blocked and vx > 0:
                        vx = 0.0                         # never drive over tape
                        driving = "fwd BLOCKED (tape ahead)"

                turning_at_junction = plan is not None and plan.state in ("TURN", "ARC")
                if auto and obstacle_cm is not None and not turning_at_junction:
                    # (4 Nov) obstacle: STOP completely and wait until it has gone (run 4 Nov 18:11:
                    # with only forward blocked it kept steering on the spot and left the track);
                    # slow down when it is nearer than OBST_SLOW_CM. A junction's 90 deg turn finishes.
                    if obstacle_cm <= OBST_STOP_CM:
                        vx = vy = wz = 0.0
                        driving = (driving or "") + " (OBSTACLE %.0f cm - waiting)" % obstacle_cm
                        blocked_time = 0.0
                    elif obstacle_cm <= OBST_SLOW_CM and vx > 0:
                        vx = min(vx, near_speed)
                        driving = (driving or "") + " (obstacle %.0f cm - slow)" % obstacle_cm
                mega.drive(vx, vy, wz)

            if signs is not None:
                signs.submit(frame)
                draw_signs(vis, signs.latest())
            # (3 Nov) bird's-eye panel to the right of the camera view (display only), every 2nd frame
            if frame_index % 2 == 0 or bev is None:
                bev = bird_view(frame, [odo.to_robot(*q) for q in path.points], target, blocked)
            if TRACK_MAP and mega is not None:
                if map_panel is None or frame_index % MAP_DRAW_EVERY == 0:
                    map_panel = tmap.draw(*(tmap.pose or (0.0, 0.0, 0.0)), size=FRAME_H)
                    label, colour = (("MAP ON", (0, 255, 0)) if mapping else ("FINDING... keep driving", (0, 200, 255))
                                     if locator is not None else ("LOCATED - tracking", (0, 255, 0)) if tracking
                                     else ("MAP OFF (press Map on/off)", (0, 0, 255)))
                    cv2.putText(map_panel, label, (6, FRAME_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
                vis = np.hstack([vis, bev, map_panel])
            else:
                vis = np.hstack([vis, bev])
            server.set_frame(vis)
            server.status.update(recording=writer is not None, fps=round(fps, 1), auto=auto,
                                 seconds=int(time.time() - record_start) if writer else 0)
            if not server.status["message"].startswith(("Saved", "Problem", "Reset", "Recording")) or frame_index % 90 == 0:
                server.status["message"] = "{}  Xc {}  W {}  offset {}{}{}{}{}{}".format(
                    centre.mode,
                    "-" if xc is None else "%.0f" % xc,
                    "-" if centre.w is None else "%.0f (%.0f cm)" % (centre.w, lane_width_cm(centre.w)),
                    "-" if xc is None else "%+.0f" % (xc - centre_x),
                    "  (problems marked: %d)" % problems if problems else "",
                    "  DRIVE " + driving if driving else "",
                    "  AHEAD %s %.0f cm" % (junction_kind, junction_cm) if junction_kind and plan is None else "",
                    "  OBSTACLE %.0f cm" % obstacle_cm if obstacle_cm is not None else "",
                    drive_note)

    except KeyboardInterrupt:
        pass

    finally:
        if mega is not None:
            mega.close()                # sends 0,0,0,0
        if signs is not None:
            signs.stop()
        if writer is not None:
            stop_recording(writer, record_path, record_frames)
            log_file.close()
        cap.release()
