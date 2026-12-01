# Power load test with the WHEELS (2026-11-06): the Nano keeps losing power while
# driving fast. Runs harder and harder stages with the CPU + GPU busy (as when the
# page runs YOLO + vision) and the motors driven by the Mega, and logs every stage to
# load_test_power.log, synced to disk - after a power cut the log shows which stage
# killed it. Run power_log.py (sudo) in a second terminal to also get the voltage.
#
# !! WHEELS OFF THE GROUND (robot on a box) - the wheels spin up to full speed !!
# Stop the live page first (./stream.sh stop): the Mega port must be free.
#
#   python3 load_test_power.py

import multiprocessing as mp
import os
import time

import load_test as LT                   # burn() / gpu() / log helpers of the first load test
from lane_lib import Mega

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "load_test_power.log")
LT.LOG = LOG


def drive_for(mega, vx, vy, wz, seconds, label):
    """Sends the command every 0.1 s; logs measured rpm and the longest gap between Mega replies."""
    LT.log("WHEELS %s  (%.0f s)" % (label, seconds))
    end = time.time() + seconds
    last_reply, worst_gap, last = time.time(), 0.0, None
    while time.time() < end:
        target = mega.drive(vx, vy, wz)
        if mega.measured != last:
            now = time.time()
            worst_gap = max(worst_gap, now - last_reply)
            last_reply, last = now, list(mega.measured)
        time.sleep(0.1)
    LT.log("   target %s | measured %s | longest gap between Mega replies %.2f s"
           % (",".join("%.0f" % t for t in target), ",".join("%.0f" % m for m in mega.measured), worst_gap))


if __name__ == "__main__":
    input("WHEELS OFF THE GROUND and the page stopped? Press Enter to start (Ctrl+C to abort) ")
    stop = mp.Event()
    procs = []
    mega = Mega()
    try:
        LT.log("START idle, wheels stopped (5 s)")
        drive_for(mega, 0, 0, 0, 5, "stopped")

        for _ in range(4):
            procs.append(mp.Process(target=LT.burn, args=(stop,)))
            procs[-1].start()
        procs.append(mp.Process(target=LT.gpu, args=(stop,)))
        procs[-1].start()
        LT.log("STAGE CPU 4 cores + GPU busy from now on")
        drive_for(mega, 0, 0, 0, 5, "stopped, CPU + GPU busy")

        for v in (0.20, 0.35, 0.45, 0.55):
            drive_for(mega, v, 0, 0, 6, "forward %.0f cm/s" % (v * 100))
        drive_for(mega, 0, 0, 0, 2, "stop")

        # the hardest moments: full speed from standstill, and straight from forward to backward
        for i in range(4):
            drive_for(mega, 0.55, 0, 0, 1.5, "kick 0 -> 55 cm/s (%d/4)" % (i + 1))
            drive_for(mega, -0.55, 0, 0, 1.5, "reverse 55 -> -55 cm/s (%d/4)" % (i + 1))
        drive_for(mega, 0, 0, 0, 2, "stop")
        drive_for(mega, 0, 0, 1.2, 4, "spin on the spot (fast)")
        drive_for(mega, 0, 0.35, 0, 4, "sideways 35 cm/s")
        drive_for(mega, 0, 0, 0, 2, "stop")
        LT.log("DONE - survived all stages")
    except KeyboardInterrupt:
        LT.log("aborted by hand")
    finally:
        stop.set()
        for p in procs:
            p.join()
        mega.close()
