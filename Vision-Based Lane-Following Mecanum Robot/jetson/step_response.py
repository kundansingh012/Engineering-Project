# Wheel PID step response (wheels OFF THE GROUND).
#
# Sends one constant wheel-speed command for a few seconds, logs the
# measured rpm of every wheel every 100 ms, and prints per wheel:
#   rise    time to first reach 90 % of the target
#   over    overshoot above the target, % of target
#   steady  mean |rpm| over the last 2 s, and its error vs the target
#   ripple  std dev over the last 2 s
# The full log goes to step_response.csv.
#
#   python3 step_response.py                  forward at 38.4 rpm (w)
#   python3 step_response.py --motion s       backward
#   python3 step_response.py --rpm 77         all wheels forward at 77 rpm

import argparse
import csv
import math
import os
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--motion", default="w", choices="wsadqe")
parser.add_argument("--rpm", type=float, help="all wheels forward at this rpm instead of --motion")
parser.add_argument("--seconds", type=float, default=8.0)
args = parser.parse_args()

WHEEL_RADIUS = 0.0373
LX = 0.08595
LY = 0.099
MOTIONS = {
    'w': ( 0.15,  0.00,  0.00), 's': (-0.15,  0.00,  0.00),
    'a': ( 0.00,  0.10,  0.00), 'd': ( 0.00, -0.10,  0.00),
    'q': ( 0.00,  0.00,  0.60), 'e': ( 0.00,  0.00, -0.60),
}
NAMES = ["FL", "FR", "BL", "BR"]


def inverse_kinematics(vx, vy, wz):
    L = LX + LY
    w = [(vx - vy - L * wz), (vx + vy + L * wz), (vx + vy - L * wz), (vx - vy + L * wz)]
    return [wi / WHEEL_RADIUS * 60 / (2 * math.pi) for wi in w]


target = [args.rpm] * 4 if args.rpm else inverse_kinematics(*MOTIONS[args.motion])

ser = serial.Serial(args.port, 115200, timeout=0)
time.sleep(2)
ser.reset_input_buffer()
rx = b""


def send(rpm):
    ser.write("{:.2f},{:.2f},{:.2f},{:.2f}\n".format(*rpm).encode())


def read_all():
    """All complete 'FL,FR,BL,BR' lines received since the last call."""
    global rx
    rx += ser.read(ser.in_waiting or 1)
    lines = rx.split(b"\n")
    rx = lines[-1]
    out = []
    for line in lines[:-1]:
        parts = line.decode(errors="ignore").strip().split(",")
        if len(parts) == 4:
            try:
                out.append([float(p) for p in parts])
            except ValueError:
                pass
    return out


log = []   # (t, FL, FR, BL, BR)
try:
    print("Target FL,FR,BL,BR: {:+.1f} {:+.1f} {:+.1f} {:+.1f} rpm for {:.0f} s. Starting in 3 s...".format(
        *target, args.seconds))
    time.sleep(3)
    read_all()
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        send(target)
        time.sleep(0.05)
        for m in read_all():
            log.append([time.time() - t0] + m)
finally:
    send([0, 0, 0, 0])
    ser.close()

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "step_response.csv")
with open(path, "w") as f:
    writer = csv.writer(f)
    writer.writerow(["t"] + NAMES)
    writer.writerows(log)

print("\n{:<4} {:>7} {:>7} {:>7} {:>7} {:>8} {:>7}".format("", "target", "rise s", "over %", "steady", "error %", "ripple"))
for i, name in enumerate(NAMES):
    tgt = abs(target[i])
    t = [row[0] for row in log]
    v = [abs(row[i + 1]) for row in log]
    rise = next((ti for ti, vi in zip(t, v) if vi >= 0.9 * tgt), None)
    over = max(0.0, (max(v) - tgt) / tgt * 100) if v else 0.0
    tail = [vi for ti, vi in zip(t, v) if ti >= args.seconds - 2.0]
    mean = sum(tail) / len(tail) if tail else 0.0
    ripple = math.sqrt(sum((x - mean) ** 2 for x in tail) / len(tail)) if tail else 0.0
    print("{:<4} {:7.1f} {:>7} {:7.0f} {:7.1f} {:8.0f} {:7.1f}".format(
        name, tgt, "%.1f" % rise if rise is not None else "never", over, mean, (mean - tgt) / tgt * 100, ripple))

# Coarse timeline: mean |rpm| of each wheel per second
print("\nper second  " + "  ".join("%6s" % n for n in NAMES))
for s in range(int(args.seconds)):
    rows = [r for r in log if s <= r[0] < s + 1]
    if rows:
        print("  %2d-%-2d s  " % (s, s + 1) + "  ".join(
            "%6.1f" % (sum(abs(r[i + 1]) for r in rows) / len(rows)) for i in range(4)))
print("\nLog saved to", path)
