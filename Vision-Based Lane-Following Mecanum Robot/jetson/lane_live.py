# Live lane detection on the phone, while driving by hand.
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
# (find_junction): a corner is never asked about - its direction is used.
# T junctions (agreed plan): when the box goes red within JUNCTION_MEMORY_CM
# of a spotted junction, the page asks "Left / Right". The robot then turns
# by itself (TurnManoeuvre: creep 18 cm, rotate / nudge until the new lanes
# are found). STOP or any pad button cancels the turn.
#
# Auto (Step 5): the Auto button makes it follow the lanes by itself
# (Steering: PD on the offset, slow). It stops when the lanes are lost,
# never drives over tape, asks at T junctions, and hands back after
# BLOCKED_GIVE_UP s blocked by tape elsewhere. Any pad button or STOP
# switches Auto off.
# Lanes lost in Auto (corners): forward until the box is red, rotate towards
# the last steering direction until green, repeat until the lanes are found
# (LostRecovery). If it was not steering, it asks which way.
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
import csv
import signal
import time

import cv2

import lane_lib
from lane_lib import (BLOCKED_GIVE_UP, FRAME_H, FRAME_W, GUARD_COVER, JUNCTION_MEMORY_CM, LANE_VX, LANE_VX_JUNCTION,
                      CORNER_COMMIT_CM, FOUND_TICKS, LOST_STEER_SIDE, SLIDE_VY, TURN_WZ, tape_side,
                      RECORD_FPS, FpsCounter, JunctionDetector, LaneCentre, LaneLabeller, LostRecovery, Mega, Steering,
                      TurnManoeuvre, apply_roi, blue_mask, draw_centre, draw_guard, draw_junction, draw_lanes,
                      find_tapes, forward_kinematics, open_camera, read_frame, save_snapshot, start_recording,
                      stop_recording, tape_ahead)
from stream_view import StreamView

# stream.sh starts this in the background, where Ctrl+C (SIGINT) is ignored;
# turn it back on so "./stream.sh stop" can close a recording properly
signal.signal(signal.SIGINT, signal.default_int_handler)

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--no-drive", action="store_true", help="no drive pad and no serial port")
args = parser.parse_args()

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


def annotate(frame, lanes, tapes, left, right, labeller, centre, cover, junction, fps, recording_s):
    vis = draw_lanes(frame, tapes, left, right, labeller, ref_row)
    vis = draw_centre(vis, centre, ref_row, centre_x)
    vis = draw_guard(vis, cover)
    vis = draw_junction(vis, junction)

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


if __name__ == "__main__":

    cap = open_camera(args.source)
    fps_counter = FpsCounter()
    labeller = LaneLabeller()
    centre = LaneCentre()
    junction = JunctionDetector()

    mega = None
    drive_note = ""
    if not args.no_drive:
        try:
            mega = Mega()
        except Exception as e:          # port missing or used by step0_keyboard_drive.py
            drive_note = "  (no driving: %s)" % e
            print("Drive pad off:", e)

    buttons = ["Record", "Snapshot", "Problem!", "Reset"] + (["Auto"] if mega is not None else [])
    sliders = [("speed", "Speed cm/s", 5, 30, 1, int(round(LANE_VX * 100)))] if mega is not None else []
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
    asked_this_block = False           # ask once per red-box stop
    turn = None                        # TurnManoeuvre while turning by itself
    halts_seen = server.halts
    auto = False                       # following the lanes by itself
    steering = Steering()
    blocked_time = 0.0                 # s blocked by tape in Auto (not at a junction)
    recovery = None                    # LostRecovery while searching for lost lanes in Auto
    both_ticks = 0                     # control ticks in a row with both lanes seen near the centre
    last_side = None                   # "left" / "right": the way it was last steering
    ask_kind = "T"                     # what the open question is about: "T" or "lost"

    writer = record_path = log_file = log = None
    record_frames = 0
    record_start = 0.0
    problems = 0
    frame_index = 0

    def t_question_due():
        """Red box after a junction or an unsure "?" (not a corner): ask which way."""
        return (since_corner_cm is None and not asked_this_block
                and (since_junction_cm is not None or since_unsure_cm is not None))

    def ask_t_junction():
        global asking, asked_this_block, ask_kind
        asking = asked_this_block = True
        ask_kind = "T"
        server.ask("T junction - which way?", ["Left", "Right"])
        print("T junction: asking which way")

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
                                      "drive", "junction", "junction_cm", "problem"])
                        server.status["message"] = "Recording " + record_path.name
                    else:
                        stop_recording(writer, record_path, record_frames)
                        log_file.close()
                        server.status["message"] = "Saved {} + .csv ({:.0f} s)".format(
                            record_path.name, record_frames / RECORD_FPS)
                        writer = log_file = log = None

                elif name == "Snapshot":
                    path = save_snapshot(frame)
                    print("Saved", path)
                    server.status["message"] = "Saved " + path.name

                elif name == "Problem!":
                    problems += 1
                    problem_now = True
                    raw = save_snapshot(frame, "problem")
                    save_snapshot(vis, "problem_vis")
                    print("Problem marked:", raw)
                    server.status["message"] = "Problem marked: " + raw.name

                elif name == "Auto":
                    auto = not auto
                    steering.reset()
                    recovery = None
                    last_side = None
                    blocked_time = 0.0
                    server.status["message"] = "AUTO ON - lane following" if auto else "AUTO OFF - manual"
                    print(server.status["message"])

                elif name == "Reset":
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
                              "" if junction_cm is None else "%.0f" % junction_cm, 1 if problem_now else 0])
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
                if not blocked:
                    asked_this_block = False

                speed = server.settings.get("speed", LANE_VX * 100) / 100.0     # m/s, from the page slider
                pad = server.drive_command()
                stop_pressed = server.halts != halts_seen
                halts_seen = server.halts
                vx = vy = wz = 0.0

                if (pad is not None or stop_pressed) and auto:
                    auto = False                         # any pad button = take over
                    recovery = None
                    server.status["message"] = "AUTO OFF - manual"
                    print(server.status["message"])

                # lanes found again (end of a turn / search): BOTH lanes, near the centre,
                # FOUND_TICKS ticks in a row - one lane alone is not trusted (corners)
                both_now = centre.mode == "BOTH" and xc is not None and abs(xc - centre_x) < LANES_FOUND_PX
                both_ticks = both_ticks + 1 if both_now else 0
                found = both_ticks >= FOUND_TICKS

                if turn is not None:
                    if pad is not None or stop_pressed:
                        server.status["message"] = "Turn cancelled - manual control"
                        turn = None
                    else:
                        vx, vy, wz = turn.step(mega.measured, dt, blocked, found)
                        driving = turn.describe()
                        if turn.state in ("DONE", "GAVE_UP"):
                            server.status["message"] = ("Turn done - lanes found" if turn.state == "DONE"
                                                        else "Turn gave up at %.0f deg - drive by hand" % turn.turned_deg)
                            print(server.status["message"])
                            turn = None
                            since_junction_cm = None
                            steering.reset()

                elif asking:
                    for choice in server.choices():
                        if ask_kind == "T":
                            turn = TurnManoeuvre(choice.lower())
                            labeller.reset()             # the old lane memory is wrong once it turns
                            driving = turn.describe()
                        else:
                            recovery = LostRecovery(choice.lower(), vx=speed * 2 / 3)
                            driving = recovery.describe()
                        asking = False
                        server.ask(None)
                        print("%s: going %s" % ("T junction" if ask_kind == "T" else "Lanes lost", choice))
                    if asking and (pad is not None or stop_pressed):
                        asking = False                   # driving by hand instead
                        server.ask(None)

                elif auto:
                    if recovery is not None:
                        # lanes lost: forward until red, rotate until green, ... (agreed plan)
                        if blocked and t_question_due():
                            recovery = None              # a junction / unsure: ask (T plan)
                            ask_t_junction()
                        else:
                            vx, vy, wz = recovery.step(mega.measured, dt, blocked, found)
                            driving = recovery.describe()
                            if recovery.state == "DONE":
                                server.status["message"] = "Lanes found again - following"
                                print(server.status["message"])
                                recovery = None
                                steering.reset()
                                since_corner_cm = corner_side = corner_left_cm = None   # that corner is done
                            elif recovery.state == "GAVE_UP":
                                server.status["message"] = "AUTO OFF: lanes lost (%s) - drive by hand" % recovery.reason
                                print(server.status["message"])
                                recovery = None
                                auto = False

                    elif xc is None:
                        steering.reset()
                        side = corner_side or last_side  # a seen corner tells the way; else the last steering
                        if side is not None:
                            recovery = LostRecovery(side, vx=speed * 2 / 3)
                            driving = recovery.describe()
                            print("Lanes lost: searching %s (%s)" % (side, "corner" if corner_side else "last steering"))
                        elif not asking:
                            asking, ask_kind = True, "lost"
                            server.ask("Lanes lost - which way?", ["Left", "Right"])
                            print("Lanes lost: asking which way")

                    elif (corner_side is not None and centre.mode != "BOTH"
                          and (corner_left_cm is None or corner_left_cm <= CORNER_COMMIT_CM)):
                        # close to a corner: no steering by one lane - straight on until the tape, then turn
                        steering.reset()
                        recovery = LostRecovery(corner_side, vx=speed * 2 / 3)
                        driving = recovery.describe()
                        print("Corner %s: straight on until the tape, then turning" % corner_side)

                    else:
                        ahead = since_junction_cm is not None or since_corner_cm is not None or since_unsure_cm is not None
                        vx_max = speed * 2 / 3 if ahead else speed
                        vx, wz = steering.step(xc - centre_x, dt, vx_max)
                        driving = "AUTO steer %+.2f" % steering.steer
                        if abs(steering.steer) > LOST_STEER_SIDE:
                            last_side = "right" if steering.steer > 0 else "left"
                        if blocked and t_question_due():
                            vx = vy = wz = 0.0
                            ask_t_junction()
                        elif blocked and tape_side(lanes) is not None:
                            # a lane at one side of the box: never drive over it - slide away sideways
                            # (mecanum), keep steering, no forward
                            away = tape_side(lanes)
                            vx = 0.0
                            vy = -SLIDE_VY if away == "left" else SLIDE_VY      # vy > 0 moves left
                            driving += " (lane at %s, sliding %s)" % (away, "right" if away == "left" else "left")
                            blocked_time = 0.0
                        elif blocked:
                            # never drive over tape: turn in place, steadily, towards the corner
                            # if one was seen, else the way it is steering / last steered
                            side = corner_side or ("right" if steering.steer > 0.05 else
                                                   "left" if steering.steer < -0.05 else last_side)
                            vx = 0.0
                            if side is None:
                                wz = 0.0
                                if not asking:
                                    asking, ask_kind = True, "lost"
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
                    if blocked and t_question_due():
                        ask_t_junction()

                mega.drive(vx, vy, wz)

            server.set_frame(vis)
            server.status.update(recording=writer is not None, fps=round(fps, 1), auto=auto,
                                 seconds=int(time.time() - record_start) if writer else 0)
            if not server.status["message"].startswith(("Saved", "Problem", "Reset", "Recording")) or frame_index % 90 == 0:
                server.status["message"] = "{}  Xc {}  W {}  offset {}{}{}{}{}".format(
                    centre.mode,
                    "-" if xc is None else "%.0f" % xc,
                    "-" if centre.w is None else "%.0f" % centre.w,
                    "-" if xc is None else "%+.0f" % (xc - centre_x),
                    "  (problems marked: %d)" % problems if problems else "",
                    "  DRIVE " + driving if driving else "",
                    "  AHEAD %s %.0f cm" % (junction_kind, junction_cm) if junction_kind else "",
                    drive_note)

    except KeyboardInterrupt:
        pass

    finally:
        if mega is not None:
            mega.close()                # sends 0,0,0,0
        if writer is not None:
            stop_recording(writer, record_path, record_frames)
            log_file.close()
        cap.release()
