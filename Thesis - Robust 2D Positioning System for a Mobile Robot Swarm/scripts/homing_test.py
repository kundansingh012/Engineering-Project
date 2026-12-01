"""
Step 3: path-integration / homing experiment - WAYPOINT approach (per
supervisor feedback, 2026-10-08: replaying fixed relative commands doesn't
scale well to long distances since it never re-checks where the robot
actually is between legs; recorded waypoints + closed-loop re-aiming does).

Drives an OUTBOUND sequence of F(distance)/T(signed angle) segments, recording
the robot's ACTUAL (x,y) position (from live IMU-fused telemetry, confirmed in
Step 1 as the more trustworthy track) after every F segment - these are the
waypoints. To return: visit the recorded waypoints in reverse order. For each
target waypoint, re-sample the robot's CURRENT actual position/heading, compute
the bearing and distance to that waypoint fresh, turn to face it, then drive
there - exactly like GPS waypoint following. This self-corrects every leg
instead of compounding a blind dead-reckoning replay. A final turn re-aligns
to the original start heading once position is homed.

Heading convention: 'T' parameters and the logged IMU heading are both in the
RAW/compass convention (clockwise-positive). Position math is standard
CCW-positive, matching the firmware's own thetaRad=-radians(heading) relation
(see mecanum_kinematics.py / final_comparison_plot.py) - bearings computed via
atan2 are converted to raw-heading targets accordingly.

Usage:
    python homing_test.py
    python homing_test.py --sequence "F(1.0),T(90),F(1.0)"
"""
import serial
import time
import datetime
import os
import math
import struct
import argparse
import threading
import re

SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

HERE = os.path.dirname(os.path.abspath(__file__))
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
TELEMETRY_LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")

DRIVE_SETTLE_S = 5.0
TURN_SETTLE_S = 5.0

DEFAULT_SEQUENCE = "F(1.0),T(90),F(1.0)"


def parse_sequence(spec):
    segments = []
    for token in spec.split(","):
        token = token.strip()
        m = re.match(r"([FT])\(([-\d.]+)\)", token)
        if not m:
            raise ValueError(f"Bad segment: {token!r} (expected F(1.0) or T(90))")
        cmd, value = m.group(1), float(m.group(2))
        segments.append((cmd, value))
    return segments


def angle_diff(a, b):
    """Shortest signed difference a-b, wrapped to [-180, 180], raw/compass convention."""
    return (a - b + 540.0) % 360.0 - 180.0


def bearing_to_raw_heading(x_from, y_from, x_to, y_to):
    """Bearing from (x_from,y_from) to (x_to,y_to) -> target RAW/compass heading
    (degrees), matching the firmware's thetaRad = -radians(heading_raw) convention
    (standard CCW math bearing = -heading_raw, so heading_raw = -bearing)."""
    bearing_ccw_rad = math.atan2(y_to - y_from, x_to - x_from)
    return (-math.degrees(bearing_ccw_rad)) % 360.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", type=str, default=DEFAULT_SEQUENCE,
                         help='Outbound segments, e.g. "F(1.0),T(90),F(1.0)" (default: %(default)s)')
    args = parser.parse_args()
    outbound = parse_sequence(args.sequence)
    print(f"Outbound sequence: {outbound}")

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
                elif raw.startswith("WHEEL,"):
                    parts = raw.split(",")
                    if len(parts) != 5:
                        continue
                    (_, rpm_fl, rpm_fr, rpm_bl, rpm_br) = parts
                    with state_lock:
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

    def do_turn(target_deg):
        send_command('T', int(round(target_deg * 100)))
        time.sleep(TURN_SETTLE_S)
        send_command('X')
        time.sleep(0.3)

    def do_drive(distance_m):
        send_command('F', int(round(distance_m * 100)))
        time.sleep(DRIVE_SETTLE_S)
        send_command('X')
        time.sleep(0.3)

    def goto_waypoint(target_x, target_y, label):
        cur_x, cur_y, cur_heading = snapshot()
        dist = math.hypot(target_x - cur_x, target_y - cur_y)
        target_heading = bearing_to_raw_heading(cur_x, cur_y, target_x, target_y)
        turn_needed = angle_diff(target_heading, cur_heading)
        print(f"[{label}] from ({cur_x:.3f},{cur_y:.3f}) heading={cur_heading:.1f} "
              f"-> target ({target_x:.3f},{target_y:.3f}): turn={turn_needed:.2f}deg, dist={dist:.3f}m")
        if abs(turn_needed) > 0.5:
            do_turn(turn_needed)
        if dist > 0.02:
            do_drive(dist)

    print("Zeroing heading/position ('Z')...")
    send_command('Z')
    time.sleep(1.0)
    start_x, start_y, start_heading = snapshot()
    print(f"Start pose: x={start_x:.3f} y={start_y:.3f} heading={start_heading:.2f}")

    # --- Outbound leg: drive the commanded sequence, recording the ACTUAL
    # position reached after every F as a waypoint. ---
    waypoints = [(start_x, start_y)]
    for i, (cmd, value) in enumerate(outbound):
        print(f"[outbound {i+1}/{len(outbound)}] {cmd}({value})...")
        if cmd == 'F':
            do_drive(value)
            waypoints.append(snapshot()[:2])
        else:
            do_turn(value)

    outbound_end_x, outbound_end_y, outbound_end_heading = snapshot()
    print(f"Outbound end pose: x={outbound_end_x:.3f} y={outbound_end_y:.3f} heading={outbound_end_heading:.2f}")
    print(f"Recorded waypoints (start -> end): {[(round(x, 3), round(y, 3)) for x, y in waypoints]}")

    # --- Homing leg: visit recorded waypoints in reverse order, re-aiming
    # from the robot's actual current position at every leg. ---
    for i in range(len(waypoints) - 2, -1, -1):
        target_x, target_y = waypoints[i]
        goto_waypoint(target_x, target_y, f"homing -> waypoint {i}")

    # Final heading correction: face the original start heading.
    cur_x, cur_y, cur_heading = snapshot()
    final_turn = angle_diff(start_heading, cur_heading)
    print(f"[final heading correction] turn={final_turn:.2f}deg")
    if abs(final_turn) > 0.5:
        do_turn(final_turn)

    final_x, final_y, final_heading = snapshot()
    homing_error_pos = math.hypot(final_x - start_x, final_y - start_y)
    homing_error_heading = angle_diff(final_heading, start_heading)
    print()
    print(f"Final pose: x={final_x:.3f} y={final_y:.3f} heading={final_heading:.2f}")
    print(f"Odometry-estimated homing error: position={homing_error_pos*100:.1f} cm, "
          f"heading={homing_error_heading:.2f} deg (vs true start)")

    send_command('X')
    time.sleep(0.5)
    telemetry_stop.set()
    time.sleep(0.3)
    ser.close()
    command_log_file.close()
    print("Done. Now physically measure the robot's actual position/heading offset from the true start mark.")


if __name__ == "__main__":
    main()
