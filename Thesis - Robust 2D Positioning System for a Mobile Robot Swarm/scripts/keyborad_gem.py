import serial
import time
import threading
import datetime
import os
import math
import struct
from pynput import keyboard
import mecanum_kinematics

# Adjust to match your Transmitter Mega's specific COM port
SERIAL_PORT = 'COM13'
BAUD_RATE = 115200

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2) # Give Arduino Mega time to complete serial reset
    print(f"Successfully linked to Transmitter on {SERIAL_PORT}")
except Exception as e:
    print(f"Serial Connection Error: {e}")
    exit()

# Command protocol: always send exactly 3 bytes - a command char plus a signed
# little-endian int16 parameter (0 for commands that don't use one). param_x100
# units: for 'F', cm (forward distance, always positive); for 'T', hundredths of
# a degree (signed - sign selects turn direction). Must match CommandPacket in
# the firmware and nrf_bridge_transmitter.ino exactly.
#
# Commanded-path logging: only 'F'/'T' have a well-defined commanded value (W/A/S/D
# are manual, duration isn't recorded) - logging these lets a later script rebuild
# the IDEAL/commanded trajectory and compare it against the odometry-estimated
# trajectories automatically, instead of requiring a manual tape measurement for
# every single test (manual measurement becomes an occasional spot-check instead).
COMMAND_LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "command_log.csv")
command_log_file = open(COMMAND_LOG_PATH, "a", buffering=1)
command_log_file.write("timestamp,cmd,param_x100\n")

def send_command(cmd_char, param_x100=0):
    ser.write(struct.pack('<ch', cmd_char.encode('ascii'), param_x100))
    if cmd_char in ('F', 'T'):
        command_log_file.write(f"{datetime.datetime.now().isoformat()},{cmd_char},{param_x100}\n")

current_keys = set()

# --- Pose telemetry (wireless, piggybacked from the receiver's ACK payload) ---
# Transmitter prints "POSE,x,y,heading,cal_sys,cal_gyro,cal_accel,cal_mag" (the
# IMU-fused pose, unchanged/original format) and "WHEEL,rpm_fl,rpm_fr,rpm_bl,rpm_br"
# as two SEPARATE alternating lines, not combined into one - combining them into a
# single larger ACK payload broke telemetry entirely on this radio/library setup
# (see notes in the firmware), so they're sent and parsed independently here. We
# read them here since this script already owns the serial connection - a separate
# process can't also open the same COM port.
TELEMETRY_LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pose_telemetry_log.csv")
telemetry_stop = threading.Event()
last_telemetry_print = 0.0
TELEMETRY_PRINT_PERIOD = 1.0  # seconds, throttle console spam (log file gets every line)

# --- Wheel-only pose (PC-side kinematics, mentor's reference-lab method) ---
# This is a comparison/verification track ONLY - the IMU-fused x/y/heading above
# (computed on the Arduino) remain the pose actually used for robot control (F/T
# commands etc). This wheel-only track is purely additive: separate state, separate
# CSV columns, never touches the Arduino-side pose or control logic. See
# mecanum_kinematics.py and thesis_odometry_plan.md (Claude memory) for why.
wheel_x = 0.0
wheel_y = 0.0
wheel_theta_rad = 0.0  # radians internally; logged in degrees for direct comparison to IMU heading
last_wheel_update_time = None

# Last-known values from each independent line type, merged into every CSV row.
last_imu = {"x": "", "y": "", "heading": "", "cal_sys": "", "cal_gyro": "", "cal_accel": "", "cal_mag": ""}
last_rpm = {"fl": "", "fr": "", "bl": "", "br": ""}

def telemetry_reader():
    global last_telemetry_print, wheel_x, wheel_y, wheel_theta_rad, last_wheel_update_time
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
            elif raw.startswith("WHEEL,"):
                parts = raw.split(",")
                if len(parts) != 5:
                    continue
                (_, rpm_fl, rpm_fr, rpm_bl, rpm_br) = parts
                last_rpm.update(fl=rpm_fl, fr=rpm_fr, bl=rpm_bl, br=rpm_br)

                # Wheel-only forward kinematics + Forward-Euler integration, using
                # measured wall-clock dt between WHEEL updates specifically (these
                # arrive roughly every other telemetry cycle, alternating with POSE).
                now = time.time()
                if last_wheel_update_time is not None:
                    dt = now - last_wheel_update_time
                    if 0 < dt < 1.0:  # sanity bound - skip integration across telemetry gaps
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

            wheel_theta_deg = math.degrees(wheel_theta_rad) % 360.0
            timestamp = datetime.datetime.now().isoformat()
            log_file.write(f"{timestamp},{last_imu['x']},{last_imu['y']},{last_imu['heading']},"
                            f"{last_imu['cal_sys']},{last_imu['cal_gyro']},{last_imu['cal_accel']},{last_imu['cal_mag']},"
                            f"{last_rpm['fl']},{last_rpm['fr']},{last_rpm['bl']},{last_rpm['br']},"
                            f"{wheel_x:.4f},{wheel_y:.4f},{wheel_theta_deg:.2f}\n")

            now = time.time()
            if now - last_telemetry_print >= TELEMETRY_PRINT_PERIOD:
                last_telemetry_print = now
                print(f"[Telemetry] IMU: x={last_imu['x']} y={last_imu['y']} heading={last_imu['heading']} | "
                      f"Wheel-only: x={wheel_x:.3f} y={wheel_y:.3f} heading={wheel_theta_deg:.2f} | "
                      f"calib(sys/gyro/accel/mag)={last_imu['cal_sys']}/{last_imu['cal_gyro']}/{last_imu['cal_accel']}/{last_imu['cal_mag']}")

telemetry_thread = threading.Thread(target=telemetry_reader, daemon=True)
telemetry_thread.start()
print(f"Telemetry logging to {TELEMETRY_LOG_PATH}")

def evaluate_movement():
    """Converts key combinations into directional character tokens."""
    if 'w' in current_keys and 'a' in current_keys:
        send_command('Q') # Diagonal Forward-Left
    elif 'w' in current_keys and 'd' in current_keys:
        send_command('E') # Diagonal Forward-Right
    elif 'w' in current_keys:
        send_command('W') # Forward
    elif 's' in current_keys:
        send_command('S') # Backward
    elif 'a' in current_keys:
        send_command('A') # Strafe Left
    elif 'd' in current_keys:
        send_command('D') # Strafe Right
    elif 'q' in current_keys:
        send_command('L') # Rotate Left
    elif 'e' in current_keys:
        send_command('R') # Rotate Right
    else:
        send_command('X') # Idle / Stop

def on_press(key):
    try:
        if hasattr(key, 'char') and key.char == 't':
            send_command('T', 9000)  # Closed-loop 90.00 degree turn (IMU-feedback, not open-loop)
            return
        if hasattr(key, 'char') and key.char == 'f':
            send_command('F', 100)  # Closed-loop 1.00m forward drive (tick-count feedback, decelerates on-board)
            return
        if hasattr(key, 'char') and key.char == 'z':
            global wheel_x, wheel_y, wheel_theta_rad
            send_command('Z')  # Zero heading (current orientation becomes 0 deg) and reset position to (0,0)
            wheel_x = 0.0  # keep the wheel-only comparison track zeroed at the same moment
            wheel_y = 0.0
            wheel_theta_rad = 0.0
            return
        if hasattr(key, 'char') and key.char in ['w', 'a', 's', 'd', 'q', 'e']:
            if key.char not in current_keys:
                current_keys.add(key.char)
                evaluate_movement()
    except AttributeError:
        pass

def on_release(key):
    try:
        if hasattr(key, 'char') and key.char == 't':
            send_command('X')
            return
        if hasattr(key, 'char') and key.char == 'f':
            send_command('X')
            return
        if hasattr(key, 'char') and key.char in ['w', 'a', 's', 'd', 'q', 'e']:
            if key.char in current_keys:
                current_keys.remove(key.char)
                evaluate_movement()
    except AttributeError:
        pass
    if key == keyboard.Key.esc:
        send_command('X')
        telemetry_stop.set()
        time.sleep(0.2)  # let the telemetry thread finish its current read before closing
        ser.close()
        command_log_file.close()
        print("Exiting...")
        return False

print("Drive active! W/A/S/D = Move | Q/E = Rotate | T = Closed-loop 90deg turn | F = Closed-loop 1m drive | Z = Zero heading/position | ESC = Safe Exit")
with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
    listener.join()
