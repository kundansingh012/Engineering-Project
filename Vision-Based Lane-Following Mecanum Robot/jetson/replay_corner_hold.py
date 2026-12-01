# Replay check for "a junction call where a corner was just confirmed is that corner"
# (2026-11-03): run 3 Nov 11:13 confirmed corner-right at 190, 150, 74 cm, then asked
# "junction" at 77 cm in the same corner. For every junction call (as the live loop would
# plan it, every 2nd frame) this lists the ones that the rule would drop: a corner call
# in the last CORNER_HOLD_CM of driving whose remaining distance matches the junction's
# within MATCH_CM. Driving from the logged odometry (pose), else 12 cm/s.
#
#   python3 replay_corner_hold.py          all recordings -> replay_corner_hold.txt

import csv
import glob
import math
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J

CORNER_HOLD_CM = 150      # a seen corner is remembered this long (JUNCTION_MEMORY_CM)
MATCH_CM = 40             # junction within this of where the corner should now be = the corner
SPEED_CM_S = 12.0         # when the log has no odometry


def replay(path):
    try:
        rows = {int(r["frame"]): r for r in csv.DictReader(open(path[:-4] + ".csv"))}
    except (OSError, KeyError):
        rows = {}
    cap = cv2.VideoCapture(path)
    det = J.JunctionDetectorV2()
    index, dist, last = 0, 0.0, None
    corner = None                         # (kind, cm left to it now)
    dropped, kept, calls_seen = [], 0, set()
    prev_kind = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        r = rows.get(index, {})
        t = float(r.get("t", index / 30.0))
        if r.get("pose_x"):
            p = (float(r["pose_x"]), float(r["pose_y"]))
            step = math.hypot(p[0] - last[0], p[1] - last[1]) if last else 0.0
            last = p
        else:
            step = SPEED_CM_S / 30.0
        dist += step
        if corner is not None:
            corner = (corner[0], corner[1] - step, corner[2] + step, corner[3], corner[4])
            if corner[2] > CORNER_HOLD_CM:
                corner = None
        if index % 2 == 0:
            kind, cm = det.update(frame)
            if kind in ("corner-left", "corner-right") and cm is not None:
                n = corner[3] + 1 if corner is not None and corner[0] == kind else 1
                span = (corner[4] if corner is not None and corner[0] == kind else cm)
                corner = (kind, cm, 0.0, n, max(span, cm))
            elif kind in J.OPTIONS and cm is not None and kind != prev_kind:
                if corner is not None and abs(cm - corner[1]) <= MATCH_CM:
                    dropped.append((t, kind, cm, corner[0], corner[1], corner[3], corner[4] - corner[1]))
                else:
                    kept += 1
            prev_kind = kind
        index += 1
    return path, dropped, kept


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines, nd, nk = [], 0, 0
    for path, dropped, kept in results:
        nd += len(dropped)
        nk += kept
        for t, kind, cm, ck, ccm, n, span in dropped:
            lines.append("%s %6.1f s  %-8s at %3.0f cm  dropped: %s expected at %3.0f cm  (%d corner calls over %.0f cm)" % (path, t, kind, cm, ck, ccm, n, span))
    lines.append("%d junction calls dropped, %d kept" % (nd, nk))
    text = "\n".join(lines)
    print(text)
    open("replay_corner_hold.txt", "w").write(text + "\n")
