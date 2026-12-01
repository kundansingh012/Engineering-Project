"""
Drives an automated N-sided square (or any regular-turn) test loop over the
wireless link, logging commands and telemetry in exactly the same CSV formats
keyborad_gem.py uses - so final_comparison_plot.py can read the result
directly, without needing a human to hold down keys for Step 1's
commanded-vs-actual-vs-measured comparison.

Default: a 1m x 1m square (F(1.00m), T(+90deg)) x 4), same shape as the
already-proven manual square tests from earlier sessions.

Usage:
    python square_test.py
    python square_test.py --side 0.5 --turn 90 --reps 4
"""
import serial
import time
import datetime
import os
import math
import struct
import argparse
import threading
import mecanum_kinematics

SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

HERE = os.path.dirname(os.path.abspath(__file__))
COMMAND_LOG_PATH = os.path.join(HERE, "command_log.csv")
TELEMETRY_LOG_PATH = os.path.join(HERE, "pose_telemetry_log.csv")

# How long to wait after each command for the robot's own closed-loop control
# to finish (well under the firmware's on-board timeouts: 8s for F, 6s for T).
DRIVE_SETTLE_S = 5.0
TURN_SETTLE_S = 5.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", type=float, default=1.0, help="side length in meters (default 1.0)")
    parser.add_argument("--turn", type=float, default=90.0, help="turn angle in degrees, signed (default 90)")
    parser.add_argument("--reps", type=int, default=4, help="number of side+turn repetitions (default 4, i.e. a square)")
    args = parser.parse_args()

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2)
    print(f"Connected to transmitter on {SERIAL_PORT}")

    command_log_file = open(COMMAND_LOG_PATH, "a", buffering=1)
    command_log_file.write("timestamp,cmd,param_x100\n")

    def send_command(cmd_char, param_x100=0):
        ser.write(struct.pack('<ch', cmd_char.encode('ascii'), param_x100))
        if cmd_char in ('F', 'T'):
            command_log_file.write(f"{datetime.datetime.now().isoformat()},{cmd_char},{param_x100}\n")

    # --- Telemetry reader thread, identical format/logic to keyborad_gem.py ---
    wheel_x = 0.0
    wheel_y = 0.0
    wheel_theta_rad = 0.0
    last_wheel_update_time = None
    last_imu = {"x": "", "y": "", "heading": "", "cal_sys": "", "cal_gyro": "", "cal_accel": "", "cal_mag": ""}
    last_rpm = {"fl": "", "fr": "", "bl": "", "br": ""}
    telemetry_stop = threading.Event()
    state_lock = threading.Lock()

    def telemetry_reader():
        nonlocal wheel_x, wheel_y, wheel_theta_rad, last_wheel_update_time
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
                elif raw.startswith("WHEEL,"):
                    parts = raw.split(",")
                    if len(parts) != 5:
                        continue
                    (_, rpm_fl, rpm_fr, rpm_bl, rpm_br) = parts
                    with state_lock:
                        last_rpm.update(fl=rpm_fl, fr=rpm_fr, bl=rpm_bl, br=rpm_br)
                        now = time.time()
                        if last_wheel_update_time is not None:
                            dt = now - last_wheel_update_time
                            if 0 < dt < 1.0:
                                w_fl = mecanum_kinematics.rpm_to_rad_s(float(rpm_fl))
                                w_fr = mecanum_kinematics.rpm_to_rad_s(float(rpm_fr))
                                w_bl = mecanum_kinematics.rpm_to_rad_s(float(rpm_bl))
                                w_br = mecanum_kinematics.rpm_to_rad_s(float(rpm_br))
                                vx, vy, wz = mecanum_kinematics.forward_kinematics(w_fl, w_fr, w_bl, w_br)
                                wheel_x += (vx * math.cos(wheel_theta_rad) - vy * math.sin(wheel_theta_rad)) * dt
                                wheel_y += (vx * math.sin(wheel_theta_rad) + vy * math.cos(wheel_theta_rad)) * dt
                                wheel_theta_rad += wz * dt
                        last_wheel_update_time = now
                else:
                    continue

                with state_lock:
                    wheel_theta_deg = math.degrees(wheel_theta_rad) % 360.0
                    timestamp = datetime.datetime.now().isoformat()
                    log_file.write(f"{timestamp},{last_imu['x']},{last_imu['y']},{last_imu['heading']},"
                                    f"{last_imu['cal_sys']},{last_imu['cal_gyro']},{last_imu['cal_accel']},{last_imu['cal_mag']},"
                                    f"{last_rpm['fl']},{last_rpm['fr']},{last_rpm['bl']},{last_rpm['br']},"
                                    f"{wheel_x:.4f},{wheel_y:.4f},{wheel_theta_deg:.2f}\n")

    telemetry_thread = threading.Thread(target=telemetry_reader, daemon=True)
    telemetry_thread.start()
    print(f"Telemetry logging to {TELEMETRY_LOG_PATH}")
    print(f"Command logging to {COMMAND_LOG_PATH}")

    # Zero heading/position so this run starts from a clean (0,0,0) reference,
    # matching the convention build_commanded_path() / load_telemetry() assume.
    print("Zeroing heading/position ('Z')...")
    send_command('Z')
    time.sleep(1.0)

    param_f = int(round(args.side * 100))
    param_t = int(round(args.turn * 100))

    for i in range(args.reps):
        print(f"[{i+1}/{args.reps}] F({args.side}m)...")
        send_command('F', param_f)
        time.sleep(DRIVE_SETTLE_S)
        send_command('X')
        time.sleep(0.3)

        print(f"[{i+1}/{args.reps}] T({args.turn}deg)...")
        send_command('T', param_t)
        time.sleep(TURN_SETTLE_S)
        send_command('X')
        time.sleep(0.3)

    print("Sequence complete. Stopping and closing...")
    send_command('X')
    time.sleep(0.5)
    telemetry_stop.set()
    time.sleep(0.3)
    ser.close()
    command_log_file.close()
    print("Done.")


if __name__ == "__main__":
    main()
