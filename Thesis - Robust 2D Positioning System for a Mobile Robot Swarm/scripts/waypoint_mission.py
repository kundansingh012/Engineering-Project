"""
Closed-loop waypoint mission - generalizes homing_test.py's self-correcting
"go to a target, re-aiming from actual current position" idea to a literal
list of target (x, y) points (not relative F/T deltas), ending at (0, 0).

Why this exists: Step 1 proved the robot's position ESTIMATE (IMU-fused pose)
is accurate against ground truth (within 0.4cm/0.3 deg). A mission built from
blind F/T command replay (square_test.py) is open-loop and accumulates error
uncorrected. But Step 3 already showed that single-shot waypoint-aware legs
(goto_waypoint() - one turn, one drive, computed from the robot's ACTUAL
current position each time) are already strongly self-correcting leg-to-leg,
since every leg re-aims from truth rather than blindly replaying a planned
move (3.6cm/2.6deg over an 8-leg round trip). So every INTERMEDIATE waypoint
here uses that same proven single-shot approach - only the FINAL target gets
an iterative multi-attempt convergence loop, since that's the one point
nothing corrects afterward and where precision actually matters.
"Go home" is just the final target (the origin) - no separate algorithm.

This is a standalone script, independent of homing_test.py - it duplicates
the small amount of bearing/distance/telemetry-reader logic that script
already proved out, rather than importing from or editing it, so that
homing_test.py (and its already-validated Step 3 result) is never put at risk
by changes made here.

Heading convention: 'T' parameters and the logged IMU heading are both in the
RAW/compass convention (clockwise-positive); position math is standard
CCW-positive (matching the firmware's thetaRad = -radians(heading) relation) -
see homing_test.py's docstring for the full explanation.

Usage:
    python waypoint_mission.py
    python waypoint_mission.py --waypoints "0.5,0.0;0.5,0.5;0.0,0.5"
    python waypoint_mission.py --waypoints "0.5,0.0;0.5,0.5;0.0,0.5" --tolerance 0.03 --max-iterations 5
"""
import serial
import time
import datetime
import os
import math
import struct
import argparse
import threading

SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

HERE = os.path.dirname(os.path.abspath(__file__))
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
TELEMETRY_LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")

DRIVE_SETTLE_S = 5.0
TURN_SETTLE_S = 5.0

DEFAULT_WAYPOINTS = "0.5,0.0;0.5,0.5;0.0,0.5"
DEFAULT_TOLERANCE_M = 0.025  # 2.5cm - well within what single closed-loop F/T segments already achieve
DEFAULT_MAX_ITERATIONS = 5
MIN_TURN_DEG = 0.5   # don't bother issuing a turn this small - noise, not real error
MIN_DRIVE_M = 0.015  # don't bother issuing a drive this small


def parse_waypoints(spec):
    waypoints = []
    for token in spec.split(";"):
        token = token.strip()
        if not token:
            continue
        x_str, y_str = token.split(",")
        waypoints.append((float(x_str), float(y_str)))
    return waypoints


def angle_diff(a, b):
    """Shortest signed difference a-b, wrapped to [-180, 180], raw/compass convention."""
    return (a - b + 540.0) % 360.0 - 180.0


def bearing_to_raw_heading(x_from, y_from, x_to, y_to):
    """Bearing from (x_from,y_from) to (x_to,y_to) -> target RAW/compass heading
    (degrees) - standard CCW math bearing = -heading_raw, so heading_raw = -bearing."""
    bearing_ccw_rad = math.atan2(y_to - y_from, x_to - x_from)
    return (-math.degrees(bearing_ccw_rad)) % 360.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--waypoints", type=str, default=DEFAULT_WAYPOINTS,
                         help='Target (x,y) points in meters, semicolon-separated, '
                              'e.g. "0.5,0.0;0.5,0.5;0.0,0.5" (default: %(default)s). '
                              'The robot always returns to (0,0) as a final waypoint.')
    parser.add_argument("--tolerance", type=float, default=DEFAULT_TOLERANCE_M,
                         help=f"Convergence tolerance in meters (default {DEFAULT_TOLERANCE_M})")
    parser.add_argument("--max-iterations", type=int, default=DEFAULT_MAX_ITERATIONS,
                         help=f"Max correction attempts per waypoint (default {DEFAULT_MAX_ITERATIONS})")
    args = parser.parse_args()
    targets = parse_waypoints(args.waypoints) + [(0.0, 0.0)]
    print(f"Mission waypoints (last one is always home): {targets}")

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

    def goto_waypoint_single_shot(target_x, target_y, label):
        """One turn + one drive toward (target_x, target_y), computed from the
        robot's actual current position - identical pattern to homing_test.py's
        goto_waypoint(), proven in Step 3 (3.6cm/2.6deg over an 8-leg round
        trip) to already be self-correcting leg-to-leg, since each leg re-aims
        from real position rather than blindly replaying a planned move. Used
        for every INTERMEDIATE waypoint - only the final target gets the
        multi-attempt convergence loop below, since there's no next leg to
        fix an intermediate miss on, but there's also nothing after the final
        target to catch it either."""
        cur_x, cur_y, cur_heading = snapshot()
        dist = math.hypot(target_x - cur_x, target_y - cur_y)
        target_heading = bearing_to_raw_heading(cur_x, cur_y, target_x, target_y)
        turn_needed = angle_diff(target_heading, cur_heading)
        print(f"[{label}] from ({cur_x:.3f},{cur_y:.3f}) heading={cur_heading:.1f} "
              f"-> target ({target_x:.3f},{target_y:.3f}): turn={turn_needed:.2f}deg, dist={dist:.3f}m")
        if abs(turn_needed) > MIN_TURN_DEG:
            do_turn(turn_needed)
        if dist > MIN_DRIVE_M:
            do_drive(dist)

    def converge_to_waypoint(target_x, target_y, label):
        """Iteratively correct toward (target_x, target_y) until within
        args.tolerance or args.max_iterations is hit - used only for the final
        target (home), where precision actually matters since nothing corrects
        it afterward."""
        for attempt in range(1, args.max_iterations + 1):
            cur_x, cur_y, cur_heading = snapshot()
            dist = math.hypot(target_x - cur_x, target_y - cur_y)
            print(f"[{label} attempt {attempt}/{args.max_iterations}] "
                  f"from ({cur_x:.3f},{cur_y:.3f}) dist_to_target={dist*100:.1f}cm")
            if dist <= args.tolerance:
                print(f"[{label}] converged within tolerance ({dist*100:.1f}cm <= {args.tolerance*100:.1f}cm)")
                return True
            target_heading = bearing_to_raw_heading(cur_x, cur_y, target_x, target_y)
            turn_needed = angle_diff(target_heading, cur_heading)
            if abs(turn_needed) > MIN_TURN_DEG:
                do_turn(turn_needed)
            # Re-sample distance after the turn (position barely changes from
            # turning in place, but using the pre-turn distance is fine here -
            # avoids an extra telemetry round-trip) and drive the remainder.
            if dist > MIN_DRIVE_M:
                do_drive(dist)
        cur_x, cur_y, _ = snapshot()
        final_dist = math.hypot(target_x - cur_x, target_y - cur_y)
        print(f"[{label}] did NOT converge after {args.max_iterations} attempts "
              f"(remaining {final_dist*100:.1f}cm) - tolerance or correction logic may need tuning")
        return False

    print("Zeroing heading/position ('Z')...")
    send_command('Z')
    time.sleep(1.0)
    start_x, start_y, start_heading = snapshot()
    print(f"Start pose: x={start_x:.3f} y={start_y:.3f} heading={start_heading:.2f}")

    results = []
    for i, (tx, ty) in enumerate(targets):
        is_last = (i == len(targets) - 1)
        label = "home" if is_last else f"waypoint {i+1}/{len(targets)}"
        if is_last:
            converged = converge_to_waypoint(tx, ty, label)
        else:
            goto_waypoint_single_shot(tx, ty, label)
            converged = None  # not attempted - only the final target is held to a convergence standard
        fx, fy, _ = snapshot()
        error_cm = math.hypot(tx - fx, ty - fy) * 100
        results.append((label, converged, error_cm))

    # Final heading correction: face the original start heading, same as homing_test.py.
    cur_x, cur_y, cur_heading = snapshot()
    final_turn = angle_diff(start_heading, cur_heading)
    print(f"[final heading correction] turn={final_turn:.2f}deg")
    if abs(final_turn) > MIN_TURN_DEG:
        do_turn(final_turn)

    final_x, final_y, final_heading = snapshot()
    homing_error_pos = math.hypot(final_x - start_x, final_y - start_y)
    homing_error_heading = angle_diff(final_heading, start_heading)

    print()
    print("=== Mission summary ===")
    for label, converged, error_cm in results:
        if converged is None:
            status = "single-shot, not held to tolerance"
        else:
            status = "OK" if converged else "DID NOT CONVERGE"
        print(f"  {label}: final error {error_cm:.1f}cm [{status}]")
    print(f"Final pose: x={final_x:.3f} y={final_y:.3f} heading={final_heading:.2f}")
    print(f"Overall homing error vs true start: position={homing_error_pos*100:.1f}cm, "
          f"heading={homing_error_heading:.2f}deg")

    send_command('X')
    time.sleep(0.5)
    telemetry_stop.set()
    time.sleep(0.3)
    ser.close()
    command_log_file.close()
    print("Done. Now physically measure the robot's actual position/heading offset from the true start mark.")


if __name__ == "__main__":
    main()
