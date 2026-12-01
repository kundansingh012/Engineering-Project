# Replay check for the obstacle stop (2026-11-04): find_obstacle on every 2nd frame of
# every recording, confirmed like the live loop (3 of the last 5), and lists each stretch
# where the robot would have stopped (<= OBST_STOP_CM) or slowed (<= OBST_SLOW_CM), with a
# frame saved for each stop so it can be checked by eye (replay_obstacle/).
#
#   python3 replay_obstacle.py          all recordings -> replay_obstacle.txt

import csv
import glob
import os
import sys
from collections import deque
from multiprocessing import Pool

import cv2

import lane_lib as L
import obstacle as O

STOP_CM, SLOW_CM = 50, 100
OUT = "replay_obstacle"


def replay(path):
    try:
        times = {int(r["frame"]): float(r["t"]) for r in csv.DictReader(open(path[:-4] + ".csv"))}
    except (OSError, KeyError, ValueError):
        times = {}
    cap = cv2.VideoCapture(path)
    recent = deque(maxlen=5)
    spells, cur, i, frames = [], None, 0, 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if i % 2 == 0:
            frames += 1
            cm, _ = O.find_obstacle(fr, L.blue_mask(fr))
            recent.append(cm)
            hits = [c for c in recent if c is not None]
            conf = min(hits) if len(hits) >= 3 else None
            kind = "STOP" if conf is not None and conf <= STOP_CM else "slow" if conf is not None and conf <= SLOW_CM else None
            t = times.get(i, i / 30.0)
            if kind and (cur is None or cur[2] != kind):
                if cur:
                    spells.append(cur)
                cur = [t, t, kind, conf]
                if kind == "STOP":
                    name = "%s/%s_%06.1f.jpg" % (OUT, os.path.basename(path)[6:-4], t)
                    vis = O.draw_obstacle(fr.copy(), conf, O.find_obstacle(fr, L.blue_mask(fr))[1])
                    cv2.imwrite(name, cv2.resize(vis, (320, 240)))
            elif kind and cur:
                cur[1] = t
                cur[3] = min(cur[3], conf)
            elif not kind and cur:
                spells.append(cur)
                cur = None
        i += 1
    if cur:
        spells.append(cur)
    return path, frames, spells


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines, stops, slows = [], 0, 0
    for path, frames, spells in results:
        for a, b, kind, cm in spells:
            if kind == "STOP":
                stops += 1
            else:
                slows += 1
            lines.append("%s %6.1f-%6.1f s  %-4s nearest %3.0f cm" % (path, a, b, kind, cm))
    lines.append("%d stop spells, %d slow-down spells (frames saved in %s/)" % (stops, slows, OUT))
    text = "\n".join(lines)
    print(text)
    open("replay_obstacle.txt", "w").write(text + "\n")
