# Replay check for auto locating (2026-11-05): drives through a recording (frames + logged
# odometry), runs Locator (fits + road test) every TRY_EVERY_S against a saved map, and
# prints when it locates and on what transform.
#
#   python3 replay_locate.py maps/map_<time>.npz recordings/lanes_<time>.avi START_S [END_S]

import csv
import math
import sys

import cv2

import junctions_v2 as J
import lane_lib as L
import locate as LO
import track_map as M

TRY_EVERY_S = 3.0

if __name__ == "__main__":
    map_path, video, start = sys.argv[1], sys.argv[2], float(sys.argv[3])
    end = float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
    tmap = M.TrackMap(); tmap.load(map_path)
    TRUTH = {}
    if len(sys.argv) > 5:
        for rr in csv.DictReader(open(sys.argv[5])):
            TRUTH[float(rr["t"])] = (float(rr["mx"]), float(rr["my"]), float(rr["mth"]))
    rows = {int(r["frame"]): r for r in csv.DictReader(open(video[:-4] + ".csv"))}
    cap = cv2.VideoCapture(video); det = J.JunctionDetectorV2(); loc = LO.Locator(tmap)
    i, next_try, was = 0, start + TRY_EVERY_S, None
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        r = rows.get(i)
        i += 1
        if not r or float(r["t"]) < start:
            continue
        t = float(r["t"])
        if t > end:
            break
        x, y, th = float(r["pose_x"]), float(r["pose_y"]), math.radians(float(r["pose_deg"]))
        loc.note_pose(x, y)
        if i % 2 == 0:
            det.update(fr)
            a = M.straight_lane_deg(det.info, float(r["w"]) if r["w"] else None)
            if a is not None:
                loc.scan.note_lane(th, a)
        if i % 5 == 0:
            loc.scan.add(L.blue_mask(fr), x, y, th)
        if t >= next_try:
            next_try = t + TRY_EVERY_S
            loc.attempt(tmap, x, y, th)
            if loc.located is not None and loc.located != was:
                rot, sx, sy = loc.located
                mx, my, mth = loc.to_map(x, y, th)
                err = ""
                if TRUTH:
                    tt = min(TRUTH, key=lambda k: abs(k - t)); tx, ty, tth = TRUTH[tt]
                    err = "  TRUE (%.0f, %.0f) %.0f deg -> error %.0f cm" % (tx, ty, math.degrees(tth) % 360, math.hypot(mx - tx, my - ty))
                print(err)
                print("%6.1f s  LOCATED  rot %5.1f deg shift (%5.0f, %5.0f)  on road %.0f%%  robot at (%.0f, %.0f) %.0f deg  [%d candidates]"
                      % (t, math.degrees(rot) % 360, sx, sy, loc.on_road * 100, mx, my, math.degrees(mth) % 360, len(loc.candidates)))
                was = loc.located
    if loc.located is None:
        print("not located; candidates:", len(loc.candidates))
