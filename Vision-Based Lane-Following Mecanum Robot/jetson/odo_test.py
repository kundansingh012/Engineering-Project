# Odometry distance check: drives straight forward until the encoders say
# DISTANCE cm, then stops. Measure the real distance with a tape measure
# and compare: real / odometry = the scale to put in lane_lib.ODO_SCALE.
#
# Stop the live page first (it uses the Mega's serial port):
#   ./stream.sh stop
#   python3 odo_test.py              (100 cm at 10 cm/s)
#   python3 odo_test.py --cm 150

import argparse
import time

import serial

from lane_lib import forward_kinematics, inverse_kinematics

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--cm", type=float, default=100.0, help="distance to drive by odometry")
parser.add_argument("--speed", type=float, default=0.10, help="m/s")
args = parser.parse_args()

ser = serial.Serial(args.port, 115200, timeout=0)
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


target = list(inverse_kinematics(args.speed, 0.0, 0.0))
distance = 0.0
try:
    print("Mark the floor at the front wheels' axle. Driving %.0f cm in 3 s..." % args.cm)
    time.sleep(3)
    last = time.time()
    while distance < args.cm:
        send(target)
        time.sleep(0.05)
        for rpm in read_all():
            now = time.time()
            vx, _, _ = forward_kinematics(rpm)
            distance += 100 * vx * (now - last)
            last = now
        print("  odometry %5.1f cm" % distance, end="\r", flush=True)
finally:
    send([0, 0, 0, 0])
    time.sleep(0.3)
    send([0, 0, 0, 0])
    ser.close()

print("\nStopped at %.1f cm by odometry. Measure the real distance the axle moved." % distance)
