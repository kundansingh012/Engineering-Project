# Replay check for the junction start distance from recent edge readings (2026-11-04):
# for every junction call that would start a plan (first call of a junction kind after
# none for 2 s), the plan's start distance with the old rule (the call's own distance)
# and the new one (nearest corner/T/junction reading of the last EDGE_MEMORY_CM of driving,
# brought closer by odometry, if > EDGE_MIN_CM ahead and > EDGE_TRUST_GAP_CM nearer).
# Needs recordings with odometry in the log (pose_x / pose_y).
#
#   python3 replay_edge_memory.py        -> replay_edge_memory.txt

import csv
import glob
import math
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J

EDGE_MEMORY_CM, EDGE_MIN_CM, EDGE_TRUST_GAP_CM = 50, 30, 20
KINDS = ("junction", "T-left", "T-right", "corner-left", "corner-right")


def replay(path):
    rows = {int(r["frame"]): r for r in csv.DictReader(open(path[:-4] + ".csv"))}
    if not rows or "pose_x" not in next(iter(rows.values())):
        return path, []
    cap = cv2.VideoCapture(path)
    det = J.JunctionDetectorV2()
    i, dist, last, edges, last_plan_t, out = 0, 0.0, None, [], -9, []
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        r = rows.get(i)
        if r and r["pose_x"]:
            p = (float(r["pose_x"]), float(r["pose_y"]))
            if last:
                dist += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p
        if i % 2 == 0:
            kind, cm = det.update(fr)
            t = float(r["t"]) if r else i / 30.0
            edges = [(at, c) for at, c in edges if dist - at <= EDGE_MEMORY_CM]
            if kind in J.OPTIONS and cm and t - last_plan_t > 2.0:
                ahead = [c - (dist - at) for at, c in edges if c - (dist - at) > EDGE_MIN_CM]
                new = ahead[-1] if ahead and ahead[-1] < cm - EDGE_TRUST_GAP_CM else cm      # most recent
                out.append((t, kind, cm, new))
            if kind in J.OPTIONS:
                last_plan_t = t
            if kind in KINDS and cm:
                edges.append((dist, cm))
        i += 1
    return path, out


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines, changed, total = [], 0, 0
    for path, out in results:
        for t, kind, old, new in out:
            total += 1
            if abs(new - old) > 0.5:
                changed += 1
                lines.append("%s %6.1f s %-8s start %3.0f cm -> %3.0f cm" % (path, t, kind, old, new))
    lines.append("%d of %d plan starts changed" % (changed, total))
    text = "\n".join(lines)
    print(text)
    open("replay_edge_memory.txt", "w").write(text + "\n")
