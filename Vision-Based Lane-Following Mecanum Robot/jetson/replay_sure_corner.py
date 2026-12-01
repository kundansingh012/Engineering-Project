# Replay check for the "sure corner cancels the junction question" rule (2026-10-30):
# for every junction call (as the live loop would plan it), would a confirmed corner
# (SURE_CORNER_CALLS calls in a row) follow before the robot gets close, with no square
# crossing bar seen? Lists those, so they can be checked against the video.
#
#   python3 replay_sure_corner.py            all recordings -> replay_sure_corner.txt

import csv
import glob
import math
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J

SURE_CORNER_CALLS = 3
WINDOW_CALLS = 30          # look this many calls (~4 s) after the junction call


def replay(path):
    try:
        rows = {int(r["frame"]): r for r in csv.DictReader(open(path[:-4] + ".csv"))}
    except (OSError, KeyError):
        rows = {}
    cap = cv2.VideoCapture(path)
    det = J.JunctionDetectorV2()
    calls = []                                        # (t, kind, cm, bar square)
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index % 2 == 0:
            kind, cm = det.update(frame)
            r = rows.get(index, {})
            w = float(r["w"]) if r.get("w") else None
            bar = J.find_bar(det.info, w)
            square = bar is not None and abs(math.degrees(bar[0])) <= J.STEM_T_MAX_YAW_DEG
            left, right = det.info["left"], det.info["right"]
            both = (left is not None and right is not None and left["bend"] == right["bend"]
                    and left["bend"] in ("left", "right"))          # both lanes bend the same way
            calls.append((float(r.get("t", index / 30.0)), kind, cm, square, both))
        index += 1

    found = []
    i = 0
    while i < len(calls):
        t, kind, cm, _, _ = calls[i]
        if kind in J.OPTIONS:
            run = 0
            bar = False
            for t2, k2, cm2, sq, both in calls[i + 1:i + 1 + WINDOW_CALLS]:
                bar = bar or sq
                run = run + 1 if both else 0
                if run >= SURE_CORNER_CALLS and not bar:
                    found.append((t, kind, cm, t2, k2))
                    break
            while i < len(calls) and calls[i][1] == kind:      # skip the rest of this call
                i += 1
            continue
        i += 1
    return path, found


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines = []
    for path, found in results:
        for t, kind, cm, t2, k2 in found:
            lines.append("%s  %6.1f s %-8s at %s cm -> cancelled at %6.1f s (%s)" % (path, t, kind, cm and round(cm), t2, k2))
    lines.append("%d junction calls would be cancelled" % sum(len(f) for _, f in results))
    text = "\n".join(lines)
    print(text)
    open("replay_sure_corner.txt", "w").write(text + "\n")
