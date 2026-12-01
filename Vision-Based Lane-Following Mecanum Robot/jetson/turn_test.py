# Rotation check: does a turn by the encoders match the real turn?
#
# Mecanum rollers slip when the robot spins in place, so the encoder heading
# can be wrong (run 18:21 on 2026-10-23: a 90 deg junction turn by the
# encoders looked like clearly more on the floor). This measures it with the
# camera: on a straight with both lanes in view, the point where the lanes
# meet shows exactly where the robot points. It spins --deg by the encoders
# (same speed as a junction turn), looks again, and the shift of that point
# is the error.
#
#   ./stream.sh stop            (the live page uses the camera and the Mega)
#   python3 turn_test.py        360 deg to the left
#   python3 turn_test.py --right

import argparse
import math
import time

import numpy as np
import serial

import lane_lib as L

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--deg", type=float, default=360.0, help="rotation by the encoders")
parser.add_argument("--right", action="store_true", help="turn right instead of left")
args = parser.parse_args()

FOCAL_PX = 870.0           # centre_path.FX_DEFAULT


def aim_x(cap, frames=20):
    """Median column where the two lanes meet, over several frames (None if not seen)."""
    xs = []
    for _ in range(frames * 3):
        frame = L.read_frame(cap)
        tapes = [t for t in L.find_tapes(L.lane_image(frame), L.REF_ROW) if t.get("is_lane")]
        left = [t for t in tapes if t["slope"] < -0.2]
        right = [t for t in tapes if t["slope"] > 0.2]
        if len(left) == 1 and len(right) == 1:
            a, b = left[0], right[0]
            y = (b["intercept"] - a["intercept"]) / (a["slope"] - b["slope"])
            xs.append(a["slope"] * y + a["intercept"])
            if len(xs) >= frames:
                break
    return float(np.median(xs)) if len(xs) >= frames // 2 else None


ser = serial.Serial(args.port, 115200, timeout=0)
cap = L.open_camera("0")
time.sleep(2)
ser.reset_input_buffer()
rx = b""


def send(rpm):
    ser.write("{:.2f},{:.2f},{:.2f},{:.2f}\n".format(*rpm).encode())


def read_all():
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


before = aim_x(cap)
if before is None:
    raise SystemExit("Both lanes must be in view: put the robot centred on a straight, pointing along it.")
print("Lanes meet at column %.0f. Turning %.0f deg %s in 2 s..." % (before, args.deg, "right" if args.right else "left"))
time.sleep(2)

sign = -1.0 if args.right else 1.0
target = list(L.inverse_kinematics(0.0, 0.0, sign * L.TURN_WZ))
turned = 0.0
try:
    read_all()
    last = time.time()
    while abs(turned) < math.radians(args.deg):
        send(target)
        time.sleep(0.05)
        for rpm in read_all():
            now = time.time()
            turned += L.forward_kinematics(rpm)[2] * (now - last)
            last = now
finally:
    send([0, 0, 0, 0])
    time.sleep(0.3)
    send([0, 0, 0, 0])
    ser.close()

time.sleep(1.0)
L.read_frame(cap)
after = aim_x(cap)
cap.release()
print("Encoders: turned %.1f deg." % math.degrees(abs(turned)))
if after is None:
    with open("turn_test.log", "a") as f:
        f.write("%s  %s, encoders %.1f deg, column %.0f -> lanes not both in view (judge by eye)\n" % (
            time.strftime("%Y-%m-%d %H:%M:%S"), "right" if args.right else "left", math.degrees(abs(turned)), before))
    raise SystemExit("Lanes not both in view after the turn (it may also have slid sideways). "
                     "Look at the robot and tell Claude the angle.")

# Turned more to the left than the encoders say -> the lanes appear further right
extra = math.degrees(math.atan((after - before) / FOCAL_PX)) * (1.0 if not args.right else -1.0)
real = math.degrees(abs(turned)) + extra
result = "Real turn %.1f deg = %.1f deg %s than the encoders. Scale for odometry: %.3f" % (
    real, abs(extra), "MORE" if extra > 0 else "LESS", real / math.degrees(abs(turned)))
print("Lanes meet at column %.0f (was %.0f)." % (after, before))
print(result)
with open("turn_test.log", "a") as f:               # so the result can be read later
    f.write("%s  %s, encoders %.1f deg, columns %.0f -> %.0f: %s\n" % (
        time.strftime("%Y-%m-%d %H:%M:%S"), "right" if args.right else "left",
        math.degrees(abs(turned)), before, after, result))
