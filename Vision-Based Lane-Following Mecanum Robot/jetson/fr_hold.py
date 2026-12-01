# Runs ONE wheel with the Mega's encoder speed control until stopped (Ctrl+C or
# kill), max 10 min, and logs its measured rpm every second to fr_hold.log.
# Made to find a wheel fault (FR, 2026-10-24). Wheels off the ground.
#
#   python3 fr_hold.py                    FR forward 38.4 rpm
#   python3 fr_hold.py --alternate        forward / backward, 3 s each
#   python3 fr_hold.py --wheel BR --rpm 20
#   python3 fr_hold.py --wheel ALL         all four wheels

import argparse
import os
import signal
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--wheel", default="FR", choices=["FL", "FR", "BL", "BR", "ALL"])
parser.add_argument("--rpm", type=float, default=38.4)
parser.add_argument("--alternate", action="store_true", help="forward / backward every 3 s")
parser.add_argument("--minutes", type=float, default=10.0, help="safety limit")
args = parser.parse_args()

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "fr_hold.log")
WHEELS = ["FL", "FR", "BL", "BR"]
INDEXES = range(4) if args.wheel == "ALL" else [WHEELS.index(args.wheel)]

stop = [False]
signal.signal(signal.SIGTERM, lambda *a: stop.__setitem__(0, True))
signal.signal(signal.SIGINT, lambda *a: stop.__setitem__(0, True))


def log(msg, mode="a"):
    with open(LOG, mode) as f:
        f.write("%s  %s\n" % (time.strftime("%H:%M:%S"), msg))


ser = serial.Serial("/dev/ttyACM0", 115200, timeout=0)
time.sleep(2)                       # the Mega resets when the port opens
ser.reset_input_buffer()
open(LOG + ".pid", "w").write(str(os.getpid()))
log("%s at %+.1f rpm%s, others 0" % (args.wheel, args.rpm, " (forward/backward 3 s each)" if args.alternate else ""), "w")

rx = b""
measured = None
start = time.time()
last_log = 0.0
try:
    while not stop[0] and time.time() - start < args.minutes * 60:
        forward = not args.alternate or int((time.time() - start) / 3) % 2 == 0
        target = [0.0] * 4
        for i in INDEXES:
            target[i] = args.rpm if forward else -args.rpm
        ser.write("{:.2f},{:.2f},{:.2f},{:.2f}\n".format(*target).encode())
        time.sleep(0.1)
        rx += ser.read(ser.in_waiting or 1)
        lines = rx.split(b"\n")
        rx = lines[-1]
        for line in lines[:-1]:
            parts = line.decode(errors="ignore").strip().split(",")
            if len(parts) == 4:
                measured = " ".join("%s %s" % (WHEELS[i], parts[i]) for i in INDEXES)
        if time.time() - last_log >= 1.0:
            log("%-4s measured %s rpm" % ("fwd" if forward else "back", measured))
            last_log = time.time()
finally:
    ser.write(b"0,0,0,0\n")
    time.sleep(0.2)
    ser.write(b"0,0,0,0\n")
    ser.close()
    log("stopped")
