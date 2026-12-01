# Step 0 (scripted): runs the keyboard test without a keyboard.
#
# Drives each motion of step0_keyboard_drive.py for 3 s (same speeds, same
# inverse kinematics), prints target and measured rpm, then tests the
# Mega's 500 ms safety stop: it stops sending in the middle of a drive and
# times how long the measured rpm takes to reach 0.
#
# WHEELS OFF THE GROUND. Watch each wheel's direction by eye: the encoders
# cannot tell direction (the Mega copies the sign from the command).
#
#   python3 step0_auto_check.py

import argparse
import math
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--seconds", type=float, default=3.0, help="time per motion")
args = parser.parse_args()

WHEEL_RADIUS = 0.0373
LX = 0.08595
LY = 0.099
SEND_PERIOD = 0.1

# Same table as step0_keyboard_drive.py
MOTIONS = [
    ('w', 'Forward',      ( 0.15,  0.00,  0.00)),
    ('s', 'Backward',     (-0.15,  0.00,  0.00)),
    ('a', 'Strafe left',  ( 0.00,  0.10,  0.00)),
    ('d', 'Strafe right', ( 0.00, -0.10,  0.00)),
    ('q', 'Rotate left',  ( 0.00,  0.00,  0.60)),
    ('e', 'Rotate right', ( 0.00,  0.00, -0.60)),
]


def inverse_kinematics(vx, vy, wz):
    L = LX + LY
    w = [(vx - vy - L * wz), (vx + vy + L * wz), (vx + vy - L * wz), (vx - vy + L * wz)]
    return [wi / WHEEL_RADIUS * 60 / (2 * math.pi) for wi in w]


ser = serial.Serial(args.port, 115200, timeout=0)
time.sleep(2)
rx = b""


def send(rpm):
    ser.write("{:.2f},{:.2f},{:.2f},{:.2f}\n".format(*rpm).encode())


def read_measured():
    global rx
    rx += ser.read(ser.in_waiting or 1)
    lines = rx.split(b"\n")
    rx = lines[-1]
    for line in reversed(lines[:-1]):
        parts = line.decode(errors="ignore").strip().split(",")
        if len(parts) == 4:
            try:
                return [float(p) for p in parts]
            except ValueError:
                pass
    return None


def drive(rpm, seconds):
    """Sends rpm every 0.1 s for seconds; returns the average measured rpm over the last second."""
    end = time.time() + seconds
    samples = []
    while time.time() < end:
        send(rpm)
        time.sleep(SEND_PERIOD)
        m = read_measured()
        if m is not None and end - time.time() < 1.0:
            samples.append(m)
    if not samples:
        return None
    return [sum(s[i] for s in samples) / len(samples) for i in range(4)]


try:
    print("Wheels must be OFF THE GROUND. Starting in 3 s...")
    time.sleep(3)

    print("\n{:<13} {:>27} | {:>27} | {}".format("Motion", "target FL FR BL BR", "measured FL FR BL BR", "worst error"))
    for key, name, (vx, vy, wz) in MOTIONS:
        target = inverse_kinematics(vx, vy, wz)
        meas = drive(target, args.seconds)
        drive([0, 0, 0, 0], 1.0)
        if meas is None:
            print("{:<13} no reply from the Mega".format(name))
            continue
        err = max(abs(abs(m) - abs(t)) / abs(t) * 100 for m, t in zip(meas, target))
        print("{:<13} {:+6.1f} {:+6.1f} {:+6.1f} {:+6.1f} | {:+6.1f} {:+6.1f} {:+6.1f} {:+6.1f} | {:4.0f} %".format(
            "%s %s" % (key, name), *target, *meas, err))

    # Safety stop: drive forward, then go silent and time until all wheels read 0
    print("\nSafety stop test: forward for 2 s, then stop sending...")
    drive(inverse_kinematics(0.15, 0, 0), 2.0)
    silent_at = time.time()
    stopped_after = None
    while time.time() - silent_at < 2.0:
        time.sleep(0.02)
        m = read_measured()
        if m is not None and all(abs(v) < 0.5 for v in m):
            stopped_after = time.time() - silent_at
            break
    if stopped_after is None:
        print("  FAIL: wheels still turning 2 s after the last message")
    else:
        # The Mega cuts the motors at 500 ms; the encoders read 0 up to 300 ms
        # later (ENCODER_TIMEOUT) and the next report is up to 100 ms after
        # that, so up to 1.0 s here still means a 0.5 s stop.
        print("  measured rpm reached 0 after {:.2f} s ({})".format(
            stopped_after, "OK" if stopped_after <= 1.0 else "TOO SLOW"))
finally:
    send([0, 0, 0, 0])
    ser.close()
    print("\nStopped.")
