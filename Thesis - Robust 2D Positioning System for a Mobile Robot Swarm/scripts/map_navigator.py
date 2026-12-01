"""
Map display + click-to-navigate + Home, built on map_builder.py's map.json
and path_planning.py's costmap/A* planner.

Renders the mapped room as an RViz-style costmap (free space white, fading
through yellow/orange to solid red right at walls/obstacles - exactly what
path_planning.py's inscribed/inflation radius model computes), overlays the
robot's live position, and lets you click anywhere to send the robot there:
the click is path-planned around every mapped obstacle, then driven using
the same single-shot-intermediate / converge-at-final pattern validated in
waypoint_mission.py (3.6cm/2.6deg over an 8-leg round trip, confirmed by
ground truth). A HOME button sends the robot to the map's origin (0,0) via
the SAME planner - not a direct straight-line convergence - since a straight
line to the origin could cut through a mapped obstacle depending on where
the robot currently is.

IMPORTANT - coordinate frame: the robot's pose is NOT zeroed automatically
here, because it only makes sense to compare against the map if the robot is
at the exact physical spot/orientation the map was traced from. Position the
robot at that same physical start mark, then press Z in THIS script's window
before clicking anything.

v1 execution is blocking (same as every other driving script in this
project): the live view pauses for the ~5-10s/leg drive time while a click is
being executed. The window may briefly show "Not Responding" during a long
multi-leg move - this is expected, not a crash.

Standalone script - duplicates (does not import) the teleop/telemetry/
single-shot/convergence logic already proven in waypoint_mission.py, per
this project's non-destructive convention. DOES import path_planning.py,
since that is a pure planning/math utility module with its own self-tests
(same role as mecanum_kinematics.py), not a hardware-interacting script.

Usage:
    python map_navigator.py
    python map_navigator.py --map-file map.json --tolerance 0.025
"""
import os
import math
import time
import datetime
import struct
import argparse
import threading
import serial
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.widgets import Button
import json

import path_planning

SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

HERE = os.path.dirname(os.path.abspath(__file__))
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
TELEMETRY_LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")
DEFAULT_MAP_PATH = os.path.join(HERE, "map.json")

DRIVE_SETTLE_S = 5.0
TURN_SETTLE_S = 5.0
MIN_TURN_DEG = 0.5
MIN_DRIVE_M = 0.015
DEFAULT_TOLERANCE_M = 0.025
DEFAULT_MAX_ITERATIONS = 5


def angle_diff(a, b):
    """Shortest signed difference a-b, wrapped to [-180, 180], raw/compass convention."""
    return (a - b + 540.0) % 360.0 - 180.0


def bearing_to_raw_heading(x_from, y_from, x_to, y_to):
    bearing_ccw_rad = math.atan2(y_to - y_from, x_to - x_from)
    return (-math.degrees(bearing_ccw_rad)) % 360.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-file", type=str, default=DEFAULT_MAP_PATH)
    parser.add_argument("--tolerance", type=float, default=DEFAULT_TOLERANCE_M)
    parser.add_argument("--max-iterations", type=int, default=DEFAULT_MAX_ITERATIONS)
    parser.add_argument("--robot-radius", type=float, default=path_planning.ROBOT_RADIUS_M)
    parser.add_argument("--inflation-radius", type=float, default=path_planning.INFLATION_RADIUS_M)
    parser.add_argument("--max-leg-length", type=float, default=path_planning.DEFAULT_MAX_LEG_LENGTH_M,
                         help="Cap legs that pass near an obstacle to this length (meters), forcing a "
                              "mid-leg recheck - off (None) by default, since each recheck costs ~10s and "
                              "the planner already keeps clear routes far from danger by default. Only set "
                              "this for a specific run with a genuinely tight passage.")
    parser.add_argument("--penalty-weight", type=float, default=path_planning.DEFAULT_PENALTY_WEIGHT,
                         help="How strongly the planner avoids the graded danger zone near walls/obstacles "
                              f"(default {path_planning.DEFAULT_PENALTY_WEIGHT}) - higher prefers a longer "
                              "route that stays further from danger over a shorter one that skirts close to it.")
    args = parser.parse_args()

    if not os.path.exists(args.map_file):
        print(f"No map found at {args.map_file} - run map_builder.py first.")
        return
    with open(args.map_file) as f:
        map_data = json.load(f)
    boundary = [tuple(p) for p in map_data["boundary"]]
    obstacles = [[tuple(p) for p in obs["points"]] for obs in map_data["obstacles"]]
    costmap = path_planning.build_costmap(boundary, obstacles,
                                           robot_radius_m=args.robot_radius,
                                           inflation_radius_m=args.inflation_radius)
    print(f"Loaded {args.map_file}: boundary={len(boundary)} pts, obstacles={len(obstacles)}, "
          f"costmap={costmap.nx}x{costmap.ny} cells")

    # The true origin (0,0) is where Z was pressed during mapping - typically
    # right where boundary tracing began, i.e. close to or on a wall, so it's
    # very often not itself a valid target. Snap "home" once to the nearest
    # reachable point instead, so Home is never rejected for being too close
    # to the exact spot it's defined relative to.
    home_target = path_planning.nearest_free_point(costmap, (0.0, 0.0))
    if home_target is None:
        print("WARNING: could not find any reachable point near the origin - Home will not work.")
        home_target = (0.0, 0.0)
    else:
        offset_cm = math.hypot(home_target[0], home_target[1]) * 100
        print(f"Home target: ({home_target[0]:.3f}, {home_target[1]:.3f}) - "
              f"{offset_cm:.1f}cm from the true origin (snapped to the nearest reachable point).")

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2)
    print(f"Connected to transmitter on {SERIAL_PORT}")

    command_log_file = open(COMMAND_LOG_PATH, "a", buffering=1)
    command_log_file.write("timestamp,cmd,param_x100\n")

    def send_command(cmd_char, param_x100=0):
        ser.write(struct.pack('<ch', cmd_char.encode('ascii'), param_x100))
        if cmd_char in ('F', 'T'):
            command_log_file.write(f"{datetime.datetime.now().isoformat()},{cmd_char},{param_x100}\n")

    state = {"x": 0.0, "y": 0.0, "heading": 0.0}
    state_lock = threading.Lock()
    telemetry_stop = threading.Event()
    last_imu = {"x": "0", "y": "0", "heading": "0", "cal_sys": "", "cal_gyro": "", "cal_accel": "", "cal_mag": ""}
    last_rpm = {"fl": "", "fr": "", "bl": "", "br": ""}
    live_track = {"x": [], "y": []}

    def telemetry_reader():
        with open(TELEMETRY_LOG_PATH, "a", buffering=1) as log_file:
            log_file.write("timestamp,x,y,heading,cal_sys,cal_gyro,cal_accel,cal_mag,"
                            "rpm_fl,rpm_fr,rpm_bl,rpm_br,wheel_x,wheel_y,wheel_theta\n")
            while not telemetry_stop.is_set():
                try:
                    raw = ser.readline().decode("utf-8", errors="ignore").strip()
                except Exception:
                    continue
                if raw.startswith("POSE,"):
                    parts = raw.split(",")
                    if len(parts) != 8:
                        continue
                    (_, x, y, heading, cal_sys, cal_gyro, cal_accel, cal_mag) = parts
                    with state_lock:
                        last_imu.update(x=x, y=y, heading=heading, cal_sys=cal_sys,
                                         cal_gyro=cal_gyro, cal_accel=cal_accel, cal_mag=cal_mag)
                        state["x"] = float(x)
                        state["y"] = float(y)
                        state["heading"] = float(heading)
                        live_track["x"].append(state["x"])
                        live_track["y"].append(state["y"])
                elif raw.startswith("WHEEL,"):
                    parts = raw.split(",")
                    if len(parts) != 5:
                        continue
                    (_, rpm_fl, rpm_fr, rpm_bl, rpm_br) = parts
                    last_rpm.update(fl=rpm_fl, fr=rpm_fr, bl=rpm_bl, br=rpm_br)
                else:
                    continue
                timestamp = datetime.datetime.now().isoformat()
                log_file.write(f"{timestamp},{last_imu['x']},{last_imu['y']},{last_imu['heading']},"
                                f"{last_imu['cal_sys']},{last_imu['cal_gyro']},{last_imu['cal_accel']},{last_imu['cal_mag']},"
                                f"{last_rpm['fl']},{last_rpm['fr']},{last_rpm['bl']},{last_rpm['br']},"
                                f"0.0000,0.0000,0.00\n")

    telemetry_thread = threading.Thread(target=telemetry_reader, daemon=True)
    telemetry_thread.start()
    print(f"Telemetry logging to {TELEMETRY_LOG_PATH}")

    def snapshot():
        with state_lock:
            return state["x"], state["y"], state["heading"]

    # --- Figure setup: costmap + boundary/obstacle outlines + live track ---
    fig, ax = plt.subplots(figsize=(9, 8))
    fig.subplots_adjust(bottom=0.15)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Click to navigate (planned path avoids mapped obstacles)')
    ax.imshow(costmap.grid, extent=costmap.extent(), origin='lower', cmap='YlOrRd', vmin=0, vmax=1)

    bx = [p[0] for p in boundary] + [boundary[0][0]]
    by = [p[1] for p in boundary] + [boundary[0][1]]
    ax.plot(bx, by, 'k-', linewidth=1.0, alpha=0.6)
    for obs in obstacles:
        ox = [p[0] for p in obs] + [obs[0][0]]
        oy = [p[1] for p in obs] + [obs[0][1]]
        ax.plot(ox, oy, 'k-', linewidth=1.0, alpha=0.6)

    ax.plot(*home_target, 'g*', markersize=18, label='home target')
    live_line, = ax.plot([], [], 'b-', linewidth=1.2, label='live position')
    live_marker = ax.annotate('', xy=(0, 0), xytext=(0, 0),
                               arrowprops=dict(facecolor='blue', edgecolor='blue', width=2, headwidth=8))
    planned_line, = ax.plot([], [], 'g--', linewidth=1.5, marker='o', markersize=4, label='planned path')
    reject_marker, = ax.plot([], [], 'rx', markersize=16, markeredgewidth=3)
    status_text = ax.text(0.02, 0.98, '', transform=ax.transAxes, fontsize=9,
                           verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.85))
    ax.legend(loc='upper right')

    zeroed = {"done": False}
    busy = {"flag": False}
    home_heading = {"deg": 0.0}
    ARROW_LEN = 0.15

    def arrow_points(x, y, heading_deg, length=ARROW_LEN):
        # heading_deg is RAW/compass (clockwise-positive); convert to standard
        # plot math (CCW-positive), same convention as pose_visualizer.py.
        rad = -math.radians(heading_deg)
        return (x, y), (x + length * math.cos(rad), y + length * math.sin(rad))

    def refresh_live_display():
        with state_lock:
            xs, ys = list(live_track["x"]), list(live_track["y"])
            cur_heading = state["heading"]
        live_line.set_data(xs, ys)
        if xs:
            (sx, sy), (ex, ey) = arrow_points(xs[-1], ys[-1], cur_heading)
            live_marker.set_position((sx, sy))
            live_marker.xy = (ex, ey)
        fig.canvas.draw()
        fig.canvas.flush_events()

    def settle_with_refresh(duration_s):
        """Like time.sleep(duration_s), but repaints the live track/heading
        arrow every ~0.2s instead of freezing until the whole command settles -
        gives a genuinely live-updating path during a turn/drive, not just
        between legs."""
        elapsed = 0.0
        step = 0.2
        while elapsed < duration_s:
            wait = min(step, duration_s - elapsed)
            time.sleep(wait)
            elapsed += wait
            if not busy["flag"]:
                return  # safety: never spin after busy was cleared elsewhere
            refresh_live_display()

    def set_status(msg):
        status_text.set_text(msg)
        fig.canvas.draw()
        fig.canvas.flush_events()

    def do_turn(target_deg, label):
        before = snapshot()
        set_status(f"{label}: turning {target_deg:.1f}deg...")
        send_command('T', int(round(target_deg * 100)))
        settle_with_refresh(TURN_SETTLE_S)
        send_command('X')
        time.sleep(0.3)
        refresh_live_display()
        after = snapshot()
        moved = math.hypot(after[0] - before[0], after[1] - before[1])
        heading_changed = abs(angle_diff(after[2], before[2]))
        print(f"  [diag] turn={target_deg:.2f}deg: pose before={before} after={after} "
              f"(moved {moved*100:.2f}cm, heading changed {heading_changed:.2f}deg)")
        if moved < 0.001 and heading_changed < 0.5:
            print("  [diag] WARNING: position/heading did not change at all after this turn command - "
                  "possible telemetry stall or unresponsive robot.")
            set_status(f"{label}: turn done, but NO movement/heading change detected (robot stalled or telemetry frozen?)")
        else:
            set_status(f"{label}: turn done, moved {moved*100:.1f}cm, heading changed {heading_changed:.1f}deg")

    def do_drive(distance_m, label):
        before = snapshot()
        set_status(f"{label}: driving {distance_m*100:.1f}cm...")
        send_command('F', int(round(distance_m * 100)))
        settle_with_refresh(DRIVE_SETTLE_S)
        send_command('X')
        time.sleep(0.3)
        refresh_live_display()
        after = snapshot()
        moved = math.hypot(after[0] - before[0], after[1] - before[1])
        print(f"  [diag] drive={distance_m:.3f}m: pose before={before} after={after} (moved {moved*100:.2f}cm)")
        if moved < 0.001:
            print("  [diag] WARNING: position did not change at all after this drive command - "
                  "possible telemetry stall or unresponsive robot.")
            set_status(f"{label}: drive done, but NO movement detected (robot stalled or telemetry frozen?)")
        else:
            set_status(f"{label}: drive done, moved {moved*100:.1f}cm")

    def goto_waypoint_single_shot(target_x, target_y, label):
        cur_x, cur_y, cur_heading = snapshot()
        dist = math.hypot(target_x - cur_x, target_y - cur_y)
        target_heading = bearing_to_raw_heading(cur_x, cur_y, target_x, target_y)
        turn_needed = angle_diff(target_heading, cur_heading)
        msg = (f"[{label}] from ({cur_x:.3f},{cur_y:.3f}) -> ({target_x:.3f},{target_y:.3f}): "
               f"turn={turn_needed:.2f}deg, dist={dist:.3f}m")
        print(msg)
        set_status(msg)
        if abs(turn_needed) > MIN_TURN_DEG:
            do_turn(turn_needed, label)
        if dist > MIN_DRIVE_M:
            do_drive(dist, label)

    def converge_to_waypoint(target_x, target_y, label):
        for attempt in range(1, args.max_iterations + 1):
            cur_x, cur_y, cur_heading = snapshot()
            dist = math.hypot(target_x - cur_x, target_y - cur_y)
            msg = f"[{label} attempt {attempt}/{args.max_iterations}] dist_to_target={dist*100:.1f}cm"
            print(msg)
            set_status(msg)
            if dist <= args.tolerance:
                msg = f"[{label}] converged within tolerance ({dist*100:.1f}cm)"
                print(msg)
                set_status(msg)
                return True
            target_heading = bearing_to_raw_heading(cur_x, cur_y, target_x, target_y)
            turn_needed = angle_diff(target_heading, cur_heading)
            if abs(turn_needed) > MIN_TURN_DEG:
                do_turn(turn_needed, f"{label} attempt {attempt}")
            if dist > MIN_DRIVE_M:
                do_drive(dist, f"{label} attempt {attempt}")
        msg = f"[{label}] did NOT converge after {args.max_iterations} attempts"
        print(msg)
        set_status(msg)
        return False

    def execute_to_target(target_xy, label, align_heading=None):
        if not zeroed["done"]:
            set_status("Press Z first (at the map's physical start mark) before navigating.")
            print("Rejected: robot has not been zeroed in this session yet - press Z.")
            return
        cur_xy = snapshot()[:2]
        cell = costmap.world_to_cell(*target_xy)
        if cell is None or costmap.is_lethal(*cell):
            reject_marker.set_data([target_xy[0]], [target_xy[1]])
            set_status(f"Rejected: {label} is outside the map or inside a wall/obstacle.")
            return
        path = path_planning.plan_path(cur_xy, target_xy, costmap,
                                        penalty_weight=args.penalty_weight,
                                        max_leg_length_m=args.max_leg_length)
        if path is None:
            reject_marker.set_data([target_xy[0]], [target_xy[1]])
            set_status(f"Rejected: no path found to {label} - unreachable.")
            return
        reject_marker.set_data([], [])
        planned_line.set_data([p[0] for p in path], [p[1] for p in path])
        set_status(f"Executing path to {label} ({len(path)-1} leg(s))...")

        for i in range(1, len(path)):
            tx, ty = path[i]
            is_last = (i == len(path) - 1)
            leg_label = label if is_last else f"via {i}/{len(path)-1}"
            if is_last:
                converge_to_waypoint(tx, ty, leg_label)
            else:
                goto_waypoint_single_shot(tx, ty, leg_label)
        planned_line.set_data([], [])

        if align_heading is not None:
            # Deterministic final step, independent of whether position
            # convergence above actually hit tolerance: face the same
            # direction the robot had at (0,0), so "home" means a known,
            # repeatable pose - not just "somewhere close".
            cur_heading = snapshot()[2]
            final_turn = angle_diff(align_heading, cur_heading)
            print(f"[{label}] final heading alignment: turn={final_turn:.2f}deg to face {align_heading:.1f}deg")
            if abs(final_turn) > MIN_TURN_DEG:
                do_turn(final_turn, f"{label} heading align")

        set_status(f"Arrived at {label}.")

    def on_click(event):
        if event.inaxes != ax or event.button != 1:
            return
        if busy["flag"]:
            print("Still executing the previous command - click ignored.")
            return
        target_xy = (event.xdata, event.ydata)
        busy["flag"] = True
        try:
            execute_to_target(target_xy, f"({target_xy[0]:.2f},{target_xy[1]:.2f})")
        finally:
            busy["flag"] = False

    def on_home(event):
        if busy["flag"]:
            print("Still executing the previous command - Home ignored.")
            return
        busy["flag"] = True
        try:
            execute_to_target(home_target, "home", align_heading=home_heading["deg"])
        finally:
            busy["flag"] = False

    def on_key(event):
        if event.key in ('z', 'Z'):
            send_command('Z')
            time.sleep(1.0)
            zeroed["done"] = True
            home_heading["deg"] = snapshot()[2]
            with state_lock:
                live_track["x"].clear()
                live_track["y"].clear()
            set_status(f"Zeroed - robot's frame now aligned with the map origin (heading={home_heading['deg']:.1f}deg).")
            print(f"Zeroed pose (heading={home_heading['deg']:.1f}deg) - make sure the robot was "
                  f"physically at the map's start mark.")
        elif event.key in ('h', 'H'):
            on_home(event)

    fig.canvas.mpl_connect('button_press_event', on_click)
    fig.canvas.mpl_connect('key_press_event', on_key)

    home_ax = fig.add_axes([0.4, 0.02, 0.2, 0.06])
    home_button = Button(home_ax, 'HOME')
    home_button.on_clicked(on_home)

    print("Position the robot at the map's physical start mark, then press Z in this window.")
    print("Click anywhere on the map to send the robot there. HOME button/H key returns to origin.")
    set_status("Press Z at the map's start mark before clicking.")

    plt.ion()
    try:
        while True:
            if not busy["flag"]:
                refresh_live_display()
            plt.pause(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        send_command('X')
        time.sleep(0.3)
        telemetry_stop.set()
        time.sleep(0.3)
        ser.close()
        command_log_file.close()
        print("Exiting.")


if __name__ == "__main__":
    main()
