"""
Manual map-recording tool: drive the robot by hand around the room's
perimeter (and around each static obstacle) using the existing continuous
teleop commands, and record the already-accurate IMU-fused (x,y) trace as a
closed polygon - producing map.json for path_planning.py / map_navigator.py
to consume.

No new hardware, no firmware changes, no autonomous exploration: the robot
has no range/obstacle sensor (confirmed - only wheel encoders + IMU), so
boundaries/obstacles are traced by the student physically driving the robot
around them once, not detected automatically.

Standalone script - duplicates (does not import) the teleop key-handling
pattern from keyborad_gem.py and the telemetry-reader thread pattern from
waypoint_mission.py, per this project's non-destructive convention: those
already-working files are never edited or imported from.

Controls:
    W/A/S/D  - move (forward/back/strafe), held-state, same as keyborad_gem.py
    Q/E      - rotate left/right, held-state
    Z        - zero pose (press FIRST, at your chosen physical start mark)
    B        - toggle boundary recording on/off
    N        - start a new obstacle trace (auto-closes any currently-open one)
    O        - end the current obstacle trace
    C        - cancel/discard the currently-open trace (boundary or obstacle)
    M        - save the map so far to map.json (safe to press multiple times)
    ESC      - safe exit (stops motors, closes serial/log files)

Usage:
    python map_builder.py
    python map_builder.py --map-file my_room.json
"""
import serial
import time
import threading
import datetime
import os
import math
import struct
import argparse
import json
from pynput import keyboard

SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

HERE = os.path.dirname(os.path.abspath(__file__))
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
TELEMETRY_LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")
RECORDING_LOG_PATH = os.path.join(HERE, "map_recording_log.csv")
DEFAULT_MAP_PATH = os.path.join(HERE, "map.json")

MIN_POINT_SPACING_M = 0.02   # decimation: only keep a new trace point if moved this far
SIMPLIFY_EPSILON_M = 0.03    # Douglas-Peucker tolerance applied before saving


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(px - cx, py - cy)


def douglas_peucker(points, epsilon):
    if len(points) < 3:
        return list(points)
    start, end = points[0], points[-1]
    max_dist, index = -1.0, 0
    for i in range(1, len(points) - 1):
        d = point_segment_distance(points[i][0], points[i][1], start[0], start[1], end[0], end[1])
        if d > max_dist:
            max_dist, index = d, i
    if max_dist > epsilon:
        left = douglas_peucker(points[:index + 1], epsilon)
        right = douglas_peucker(points[index:], epsilon)
        return left[:-1] + right
    return [start, end]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-file", type=str, default=DEFAULT_MAP_PATH,
                         help=f"Where to save the map (default: {DEFAULT_MAP_PATH})")
    args = parser.parse_args()

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2)
    print(f"Connected to transmitter on {SERIAL_PORT}")

    command_log_file = open(COMMAND_LOG_PATH, "a", buffering=1)
    command_log_file.write("timestamp,cmd,param_x100\n")
    recording_log_file = open(RECORDING_LOG_PATH, "a", buffering=1)
    recording_log_file.write("timestamp,event,label,point_count\n")

    def log_event(event, label, point_count):
        recording_log_file.write(f"{datetime.datetime.now().isoformat()},{event},{label},{point_count}\n")

    def send_command(cmd_char, param_x100=0):
        ser.write(struct.pack('<ch', cmd_char.encode('ascii'), param_x100))
        if cmd_char in ('F', 'T'):
            command_log_file.write(f"{datetime.datetime.now().isoformat()},{cmd_char},{param_x100}\n")

    # --- Live pose state (IMU-fused), same pattern as waypoint_mission.py ---
    state = {"x": 0.0, "y": 0.0, "heading": 0.0}
    state_lock = threading.Lock()
    telemetry_stop = threading.Event()
    last_imu = {"x": "0", "y": "0", "heading": "0", "cal_sys": "", "cal_gyro": "", "cal_accel": "", "cal_mag": ""}
    last_rpm = {"fl": "", "fr": "", "bl": "", "br": ""}

    # --- Map-recording state, guarded by map_lock (written from both the
    # pynput key-listener thread and the telemetry thread) ---
    map_lock = threading.Lock()
    active = {"what": None}            # None | "boundary" | "obstacle"
    boundary_points = []
    current_obstacle_points = []
    obstacles = []                     # list of {"id": str, "points": [[x,y],...]}
    obstacle_counter = {"n": 0}
    last_recorded_xy = {"xy": None}

    # Resume from an existing map.json if one is already there, so a second
    # session can add obstacles without re-tracing the boundary. Requires the
    # robot to be physically zeroed ('Z') at the SAME start mark as the loaded
    # map - the coordinate frame is only meaningful relative to that.
    if os.path.exists(args.map_file):
        try:
            with open(args.map_file) as f:
                loaded = json.load(f)
            boundary_points.extend(loaded.get("boundary", []))
            for obs in loaded.get("obstacles", []):
                obstacles.append({"id": obs["id"], "points": list(obs["points"])})
            obstacle_counter["n"] = len(obstacles)
            print(f"Loaded existing map from {args.map_file}: boundary={len(boundary_points)} pts, "
                  f"obstacles={len(obstacles)}. Press Z at the SAME physical start mark as last time.")
            print("Pressing B will start a NEW boundary trace that REPLACES the loaded one - "
                  "N adds a new obstacle on top of the loaded ones without touching the boundary.")
        except Exception as e:
            print(f"Could not load existing map ({e}) - starting fresh.")
    else:
        print(f"No existing map at {args.map_file} - starting fresh.")

    def snapshot():
        with state_lock:
            return state["x"], state["y"], state["heading"]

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
                    last_imu.update(x=x, y=y, heading=heading, cal_sys=cal_sys,
                                     cal_gyro=cal_gyro, cal_accel=cal_accel, cal_mag=cal_mag)
                    with state_lock:
                        state["x"] = float(x)
                        state["y"] = float(y)
                        state["heading"] = float(heading)

                    # Point decimation: only record if actively tracing and moved
                    # far enough since the last recorded point for this buffer.
                    with map_lock:
                        what = active["what"]
                        if what is not None:
                            px, py = float(x), float(y)
                            last_xy = last_recorded_xy["xy"]
                            if last_xy is None or math.hypot(px - last_xy[0], py - last_xy[1]) >= MIN_POINT_SPACING_M:
                                if what == "boundary":
                                    boundary_points.append([px, py])
                                elif what == "obstacle":
                                    current_obstacle_points.append([px, py])
                                last_recorded_xy["xy"] = (px, py)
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

    def save_map():
        with map_lock:
            b_simplified = douglas_peucker(boundary_points, SIMPLIFY_EPSILON_M) if len(boundary_points) >= 2 else list(boundary_points)
            obs_out = []
            for obs in obstacles:
                pts = douglas_peucker(obs["points"], SIMPLIFY_EPSILON_M) if len(obs["points"]) >= 2 else list(obs["points"])
                obs_out.append({"id": obs["id"], "points": pts})
            still_open = active["what"]
            b_count, o_count = len(boundary_points), len(obstacles)
        data = {
            "metadata": {
                "created": datetime.datetime.now().isoformat(),
                "units": "meters",
                "coordinate_frame_note": "x,y relative to wherever Z was pressed at the start of this recording session",
                "heading_convention": "ccw_math_for_xy_bearing",
            },
            "boundary": b_simplified,
            "obstacles": obs_out,
        }
        with open(args.map_file, "w") as f:
            json.dump(data, f, indent=2)
        warn = f" (WARNING: a {still_open} trace is still open - close it with B/O before this is a complete map)" if still_open else ""
        print(f"Saved {args.map_file}: boundary={len(b_simplified)} pts (from {b_count} raw), "
              f"obstacles={o_count}{warn}")

    # --- Teleop: exact duplicate of keyborad_gem.py's held-key pattern ---
    current_keys = set()
    zeroed = {"done": False}

    def evaluate_movement():
        if 'w' in current_keys and 'a' in current_keys:
            send_command('Q')
        elif 'w' in current_keys and 'd' in current_keys:
            send_command('E')
        elif 'w' in current_keys:
            send_command('W')
        elif 's' in current_keys:
            send_command('S')
        elif 'a' in current_keys:
            send_command('A')
        elif 'd' in current_keys:
            send_command('D')
        elif 'q' in current_keys:
            send_command('L')
        elif 'e' in current_keys:
            send_command('R')
        else:
            send_command('X')

    def on_press(key):
        try:
            if hasattr(key, 'char') and key.char == 'z':
                send_command('Z')
                zeroed["done"] = True
                print("Zeroed pose - this is the map's origin.")
                return
            if hasattr(key, 'char') and key.char == 'b':
                with map_lock:
                    if active["what"] == "boundary":
                        active["what"] = None
                        n = len(boundary_points)
                        log_event("BOUNDARY_END", "boundary", n)
                        print(f"Boundary recording stopped ({n} points).")
                    elif active["what"] == "obstacle":
                        print("An obstacle trace is currently open - finish it with O (or cancel with C) first.")
                    elif not zeroed["done"]:
                        print("Press Z first (at your chosen physical start mark) before recording - "
                              "the coordinate frame isn't defined yet.")
                    else:
                        boundary_points.clear()
                        last_recorded_xy["xy"] = None
                        active["what"] = "boundary"
                        log_event("BOUNDARY_START", "boundary", 0)
                        print("Boundary recording started - drive the room's perimeter, press B again when done.")
                return
            if hasattr(key, 'char') and key.char == 'n':
                with map_lock:
                    if active["what"] == "boundary":
                        print("The boundary trace is currently open - finish it with B (or cancel with C) first.")
                        return
                    if not zeroed["done"]:
                        print("Press Z first (at your chosen physical start mark) before recording - "
                              "the coordinate frame isn't defined yet.")
                        return
                    if active["what"] == "obstacle":
                        obstacle_counter["n"] += 1
                        obstacles.append({"id": f"obstacle_{obstacle_counter['n']}", "points": list(current_obstacle_points)})
                        log_event("OBSTACLE_END", obstacles[-1]["id"], len(current_obstacle_points))
                        print(f"(auto-closed previous obstacle trace with {len(current_obstacle_points)} points - "
                              "press O instead of N next time to close deliberately)")
                    current_obstacle_points.clear()
                    last_recorded_xy["xy"] = None
                    active["what"] = "obstacle"
                    label = f"obstacle_{obstacle_counter['n'] + 1}"
                    log_event("OBSTACLE_START", label, 0)
                    print(f"New obstacle trace started ({label}) - drive around it, press O when done.")
                return
            if hasattr(key, 'char') and key.char == 'o':
                with map_lock:
                    if active["what"] != "obstacle":
                        print("No obstacle trace is currently open (start one with N).")
                        return
                    obstacle_counter["n"] += 1
                    obstacles.append({"id": f"obstacle_{obstacle_counter['n']}", "points": list(current_obstacle_points)})
                    active["what"] = None
                    log_event("OBSTACLE_END", obstacles[-1]["id"], len(current_obstacle_points))
                    print(f"Obstacle trace closed: {obstacles[-1]['id']} ({len(current_obstacle_points)} points).")
                return
            if hasattr(key, 'char') and key.char == 'c':
                with map_lock:
                    what = active["what"]
                    if what is None:
                        print("Nothing to cancel.")
                        return
                    if what == "boundary":
                        boundary_points.clear()
                    else:
                        current_obstacle_points.clear()
                    active["what"] = None
                    log_event("CANCEL", what, 0)
                    print(f"Cancelled the open {what} trace.")
                return
            if hasattr(key, 'char') and key.char == 'm':
                save_map()
                log_event("SAVE", args.map_file, 0)
                return
            if hasattr(key, 'char') and key.char in ['w', 'a', 's', 'd', 'q', 'e']:
                if key.char not in current_keys:
                    current_keys.add(key.char)
                    evaluate_movement()
        except AttributeError:
            pass

    def on_release(key):
        try:
            if hasattr(key, 'char') and key.char in ['w', 'a', 's', 'd', 'q', 'e']:
                if key.char in current_keys:
                    current_keys.remove(key.char)
                    evaluate_movement()
        except AttributeError:
            pass
        if key == keyboard.Key.esc:
            send_command('X')
            if boundary_points or obstacles or active["what"] is not None:
                print("Auto-saving map before exit...")
                save_map()
            telemetry_stop.set()
            time.sleep(0.2)
            ser.close()
            command_log_file.close()
            recording_log_file.close()
            print("Exiting...")
            return False

    print("Map builder active!")
    print("W/A/S/D = Move | Q/E = Rotate | Z = Zero pose (press first) |")
    print("B = toggle boundary recording | N = new obstacle | O = end obstacle | C = cancel open trace |")
    print("M = save map | ESC = safe exit (auto-saves if anything was recorded)")
    with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
        listener.join()


if __name__ == "__main__":
    main()
