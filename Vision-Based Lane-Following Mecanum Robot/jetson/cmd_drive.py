# Temporary command controller (2026-10-30): drive the robot by typed commands -
# a distance or a turn by the encoders, or a velocity for a time. Separate from
# the live page (lane_live_path.py / stream.sh): stop that first, both need the
# Mega. Phone page for the same commands: ./cmd_web.sh start
#
#   ./stream.sh stop
#   python3 cmd_drive.py                      type commands, one per line
#   python3 cmd_drive.py "f 20 3; t 90"          20 cm/s for 3 s, then turn left
#   python3 cmd_drive.py "fm 8; t 90; fm 4; t 90; fm 8; t 90; fm 4; t 90"   8 x 4 m rectangle
#   python3 cmd_drive.py --file moves.txt     run the commands in a file
#
# Commands (speeds in cm/s, distances in METRES, angles in deg, + = left):
#   f SPEED SEC      forward for SEC s    b SPEED SEC   backward
#   l SPEED SEC      slide left           r SPEED SEC   slide right
#   fm M [SPEED]     forward M metres     bm M [SPEED]  backward
#   lm M [SPEED]     slide left M metres  rm M [SPEED]  slide right
#                    (by the encoders, heading held straight; default SPEED 20 cm/s)
#   t DEG [DEG/S]    turn on the spot by the encoders (t 90 = left, t -90 = right)
#   v VX VY WZ SEC   any velocity for SEC s (VX forward, VY left cm/s, WZ deg/s left)
#   s SEC            stand still
#   q                quit
# Several commands on one line: separate them with ";". Ctrl+C stops at once.

import argparse
import math
import signal
import time

import lane_lib as L

MAX_SPEED_CM = 40.0        # cm/s, limit for f/b/l/r/v
MAX_WZ_DEG = 90.0          # deg/s, limit for turns and v
TURN_SPEED_DEG = math.degrees(L.TURN_WZ)   # default turn speed: the same as junction turns (~26 deg/s)
TICK = 0.05                # s between commands to the Mega (it stops by itself after 0.5 s without one)
MAX_SEC = 30.0             # longest single timed command (v, s)
DRIVE_SPEED_CM = 20.0      # default speed for f/b/l/r
SLOW_CM = 15.0             # slow down for the last this many cm (stops closer to the distance)
SLOW_SPEED_CM = 8.0
HEADING_GAIN = 2.0         # rad/s of correction per rad of heading error while driving straight
HEADING_MAX_WZ = 0.3       # rad/s, most correction

stop = [False]
signal.signal(signal.SIGINT, lambda *a: stop.__setitem__(0, True))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def hold(mega, vx_cm, vy_cm, wz_deg, seconds):
    """Drives this velocity for this long; returns (forward cm, sideways cm, turned deg) by the encoders."""

    vx, vy = clamp(vx_cm, MAX_SPEED_CM) / 100.0, clamp(vy_cm, MAX_SPEED_CM) / 100.0
    wz = math.radians(clamp(wz_deg, MAX_WZ_DEG))
    moved = [0.0, 0.0, 0.0]
    start = last = time.time()
    while not stop[0] and time.time() - start < min(seconds, MAX_SEC):
        mega.drive(vx, vy, wz)
        time.sleep(TICK)
        now = time.time()
        for i, value in enumerate(L.forward_kinematics(mega.measured)):
            moved[i] += value * (now - last)
        last = now
    mega.drive(0, 0, 0)
    return moved[0] * 100, moved[1] * 100, math.degrees(moved[2])


def turn(mega, degrees, speed_deg=TURN_SPEED_DEG):
    """Turns on the spot until the encoders say DEG (as junction turns do); returns the deg turned."""

    wz = math.radians(math.copysign(min(abs(speed_deg), MAX_WZ_DEG), degrees))
    turned = 0.0
    start = last = time.time()
    while not stop[0] and abs(turned) < abs(math.radians(degrees)) and time.time() - start < MAX_SEC:
        mega.drive(0, 0, wz)
        time.sleep(TICK)
        now = time.time()
        turned += L.forward_kinematics(mega.measured)[2] * (now - last)
        last = now
    mega.drive(0, 0, 0)
    return math.degrees(turned)


def distance(mega, metres, forward=True, speed_cm=DRIVE_SPEED_CM):
    """Drives METRES (negative = back / right) by the encoders, holding the heading it
    started with; returns (cm moved along the way, cm off sideways, heading error deg)."""

    target = abs(metres) * 100.0
    sign = math.copysign(1.0, metres)
    speed = min(abs(speed_cm), MAX_SPEED_CM)
    limit = target / max(speed, SLOW_SPEED_CM) * 2 + 10      # s, generous: stops a runaway
    along = across = th = 0.0
    start = last = time.time()
    while not stop[0] and along < target and time.time() - start < limit:
        v = sign * min(speed, SLOW_SPEED_CM if target - along < SLOW_CM else speed) / 100.0
        wz = clamp(-HEADING_GAIN * th, HEADING_MAX_WZ)      # keep pointing the way it started
        mega.drive(v if forward else 0.0, 0.0 if forward else v, wz)
        time.sleep(TICK)
        now = time.time()
        vx, vy, w = L.forward_kinematics(mega.measured)
        dt = now - last
        last = now
        th += w * dt
        # robot-frame speeds -> along / across the starting direction
        d_along, d_across = (vx, vy) if forward else (vy, -vx)
        along += abs(d_along * math.cos(th) - d_across * math.sin(th)) * dt * 100
        across += (d_along * math.sin(th) + d_across * math.cos(th)) * dt * 100
    mega.drive(0, 0, 0)
    return along, across, math.degrees(th)


def run(mega, line):
    """One command; returns False to quit."""

    parts = line.split()
    if not parts:
        return True
    name = parts[0].lower()
    try:
        args = [float(p) for p in parts[1:]]
    except ValueError:
        print("  ? numbers expected: %r" % line)
        return True
    stop[0] = False

    if name == "q":
        return False
    if name == "t" and len(args) in (1, 2):
        print("  turned %.1f deg (encoders)" % turn(mega, *args))
    elif name == "s" and len(args) == 1:
        hold(mega, 0, 0, 0, args[0])
    elif name == "v" and len(args) == 4:
        print("  moved %.1f cm forward, %.1f cm left, turned %.1f deg (encoders)" % hold(mega, *args))
    elif name in ("f", "b", "l", "r") and len(args) == 2:
        speed, seconds = args
        vx, vy = {"f": (speed, 0), "b": (-speed, 0), "l": (0, speed), "r": (0, -speed)}[name]
        print("  moved %.1f cm forward, %.1f cm left, turned %.1f deg (encoders)" % hold(mega, vx, vy, 0, seconds))
    elif name in ("fm", "bm", "lm", "rm") and len(args) in (1, 2):
        metres = args[0] if name in ("fm", "lm") else -args[0]
        along, across, th = distance(mega, metres, name in ("fm", "bm"), *args[1:])
        print("  moved %.2f m (%.1f cm off to the side, heading %+.1f deg) by the encoders" % (along / 100, across, th))
    else:
        print("  ? %r - use e.g. f 20 3 (20 cm/s for 3 s), fm 1 (1 m), t 90 (turn left), t -90 (right)" % line)
    if stop[0]:
        print("  stopped (Ctrl+C)")
    return True


def commands(text):
    return [c.strip() for c in text.replace("\n", ";").split(";") if c.strip() and not c.strip().startswith("#")]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("moves", nargs="?", help='commands to run, e.g. "f 15 2; t 90"')
    parser.add_argument("--file", help="file with one command per line")
    parser.add_argument("--port", default=L.MEGA_PORT)
    args = parser.parse_args()

    mega = L.Mega(args.port)
    try:
        if args.moves or args.file:
            for c in commands(args.moves or open(args.file).read()):
                print(">", c)
                if not run(mega, c) or stop[0]:
                    break
        else:
            print("Commands: f/b/l/r CM/S SEC | fm/bm/lm/rm METRES [CM/S] | t DEG [DEG/S] | v VX VY WZ SEC | s SEC | q   (+ = left)")
            while True:
                stop[0] = False
                try:
                    line = input("> ")
                except EOFError:
                    break
                if not all(run(mega, c) for c in commands(line)):
                    break
    finally:
        mega.close()
        print("Motors off.")
