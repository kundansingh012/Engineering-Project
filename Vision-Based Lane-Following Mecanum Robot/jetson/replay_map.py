# Builds the track map (track_map.py) from a recording: camera frames + the logged
# odometry pose, every MAP_EVERY frames, no updates while turning fast. -> maps/
#
#   python3 replay_map.py recordings/lanes_<time>.avi [more ...]

import csv
import math
import os
import sys
import time

import cv2

import junctions_v2 as J
import lane_lib as L
import track_map as M

MAP_EVERY = 5

if __name__ == "__main__":
    os.makedirs("maps", exist_ok=True)
    for path in [a for a in sys.argv[1:] if not a.startswith("--")]:
        rows = {int(r["frame"]): r for r in csv.DictReader(open(path[:-4] + ".csv"))}
        cap = cv2.VideoCapture(path)
        tmap = M.TrackMap()
        snap = "--no-snap" not in sys.argv
        det = J.JunctionDetectorV2()
        i, prev, t0, n = 0, None, time.time(), 0
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            r = rows.get(i)
            if r and r.get("pose_x"):
                x, y, th = float(r["pose_x"]), float(r["pose_y"]), math.radians(float(r["pose_deg"]))
                if snap:
                    x, y, th = tmap.follow(x, y, th)
                    if i % 2 == 0:
                        det.update(fr)
                        a = M.straight_lane_deg(det.info, float(r["w"]) if r.get("w") else None)
                        if a is not None and i % MAP_EVERY == 0:
                            tmap.snap(a)
                tmap.trail(x, y)
                rate = abs(th - prev[1]) / max(float(r["t"]) - prev[0], 1e-3) if prev else 0.0
                prev = (float(r["t"]), th)
                if i % MAP_EVERY == 0 and rate < M.MAX_TURN_RATE:
                    tmap.add(L.blue_mask(fr), x, y, th)
                    n += 1
            i += 1
        out = "maps/replay_%s%s.png" % (os.path.basename(path)[6:-4], "_snap" if snap else "")
        cv2.imwrite(out, tmap.draw(x, y, th, size=800))
        print(out, "%d updates, %d heading snaps" % (n, tmap.snaps))
