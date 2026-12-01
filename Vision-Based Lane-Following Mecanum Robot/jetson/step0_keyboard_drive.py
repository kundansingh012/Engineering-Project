# Step 0: keyboard motor check (home robot: Jetson Nano + Arduino Mega)
#
# Drives the rover from the keyboard so every wheel, encoder and the serial
# link can be checked before any lane work.
#
# Reused code:
#   - key reading, key table, stop on exit: Week3/TaskC4/keyboard_control.py
#   - inverse_kinematics(), send_wheel_speeds(), test speeds:
#     Week8/Group14 - Lab8/TaskA3_Jetson.py
#
# The Mega sketch (arduino/rover_arduino/rover_arduino.ino) stops the wheels
# if no message arrives for 500 ms, so the current command is re-sent every
# 0.1 s. It replies with the measured wheel speeds, which are printed.
#
# Run on the Nano in a terminal (works over SSH):
#   python3 step0_keyboard_drive.py --port /dev/ttyACM0

import argparse
import math
import select
import sys
import termios
import time
import tty

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0",
                    help="Mega serial port (ls /dev/ttyUSB* /dev/ttyACM* /dev/ttyCH341USB*)")
args = parser.parse_args()


# ============================================================
# SERIAL COMMUNICATION
# ============================================================

BAUD_RATE = 115200
SEND_PERIOD = 0.1          # s, must stay well under the Mega's 500 ms timeout

ser = serial.Serial(args.port, BAUD_RATE, timeout=0)
time.sleep(2)  # wait for Arduino to reset after serial connection opens


# ============================================================
# ROBOT GEOMETRY (from the Lab 8 handout)
# ============================================================

WHEEL_RADIUS = 0.0373      # r, metres
LX = 0.08595                # half the front-rear wheel axis length, metres
LY = 0.099                  # half the left-right wheel axis length, metres


# ============================================================
# KEY TABLE (speeds from the TaskA3 motion_data table)
# ============================================================

KEY_MAP = {
    #       vx,    vy,    wz
    'w': (( 0.15,  0.00,  0.00), 'Forward'),
    's': ((-0.15,  0.00,  0.00), 'Backward'),
    'a': (( 0.00,  0.10,  0.00), 'Strafe left'),
    'd': (( 0.00, -0.10,  0.00), 'Strafe right'),
    'q': (( 0.00,  0.00,  0.60), 'Rotate left'),
    'e': (( 0.00,  0.00, -0.60), 'Rotate right'),
    ' ': (( 0.00,  0.00,  0.00), 'Stop'),
}


# ============================================================
# INVERSE KINEMATICS (same as Lab 8 Task A3)
# ============================================================

def inverse_kinematics(vx, vy, wz):

    L = LX + LY

    w_fl = (1 / WHEEL_RADIUS) * (vx - vy - L * wz)
    w_fr = (1 / WHEEL_RADIUS) * (vx + vy + L * wz)
    w_bl = (1 / WHEEL_RADIUS) * (vx + vy - L * wz)
    w_br = (1 / WHEEL_RADIUS) * (vx - vy + L * wz)

    FL = w_fl * 60 / (2 * math.pi)
    FR = w_fr * 60 / (2 * math.pi)
    BL = w_bl * 60 / (2 * math.pi)
    BR = w_br * 60 / (2 * math.pi)

    return FL, FR, BL, BR


# ============================================================
# SERIAL HELPERS
# ============================================================

def send_wheel_speeds(FL, FR, BL, BR):

    command = f"{FL:.2f},{FR:.2f},{BL:.2f},{BR:.2f}\n"
    ser.write(command.encode())


rx_buffer = b""


def read_measured_speeds():
    """Returns the newest complete "FL,FR,BL,BR" line from the Mega, or None."""

    global rx_buffer

    rx_buffer += ser.read(ser.in_waiting or 1)
    lines = rx_buffer.split(b"\n")
    rx_buffer = lines[-1]          # keep the unfinished line for next time

    for line in reversed(lines[:-1]):
        parts = line.decode(errors="ignore").strip().split(",")
        if len(parts) == 4:
            try:
                return [float(p) for p in parts]
            except ValueError:
                pass
    return None


def read_key(timeout):
    """Returns the key pressed within timeout seconds, or None."""

    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if ready:
        return sys.stdin.read(1)
    return None


# ============================================================
# MAIN LOOP
# ============================================================

def main():
    print("Keyboard motor check. Lift the wheels off the ground first!")
    print("  w Forward   s Backward   a Strafe left   d Strafe right")
    print("  q Rotate left   e Rotate right   space Stop   x Quit")
    print("Ready.")

    label = 'Stop'
    target = (0.0, 0.0, 0.0, 0.0)
    measured = [0.0, 0.0, 0.0, 0.0]
    next_send = 0.0

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            key = read_key(max(0.0, next_send - time.time()))
            if key is not None:
                key = key.lower()
                if key == 'x':
                    break
                entry = KEY_MAP.get(key)
                if entry is not None:
                    (vx, vy, wz), label = entry
                    target = inverse_kinematics(vx, vy, wz)
                    print(f"\n{label}: vx = {vx:.2f} m/s, vy = {vy:.2f} m/s, wz = {wz:.2f} rad/s")

            now = time.time()
            if now >= next_send:
                next_send = now + SEND_PERIOD
                send_wheel_speeds(*target)

                reply = read_measured_speeds()
                if reply is not None:
                    measured = reply

                print("  target FL,FR,BL,BR {:+6.1f} {:+6.1f} {:+6.1f} {:+6.1f} | "
                      "measured {:+6.1f} {:+6.1f} {:+6.1f} {:+6.1f} rpm".format(*target, *measured),
                      end="\r", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        send_wheel_speeds(0, 0, 0, 0)
        ser.close()
        print("\nStopped.")


if __name__ == '__main__':
    main()
