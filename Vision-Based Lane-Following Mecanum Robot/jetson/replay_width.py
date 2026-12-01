# Replay check for the measured lane width (2026-11-02):
#  1. lane width in cm along every recording (from the logged W and from the raw
#     both-lanes width xr - xl), flagging stretches where it changes by more than 10 %;
#  2. every junction call: crossing bar (direction, distance) and where the junction
#     middle is placed, with the OLD rule (focal from W assuming 58 cm lanes, middle at
#     half of 58 cm) and the NEW one (fixed camera focal, half the measured width).
#
#   python3 replay_width.py            all recordings -> replay_width.txt

import csv
import glob
import math
import statistics as st
import sys
from multiprocessing import Pool

import cv2

import centre_path as C
import junctions_v2 as J
import lane_lib as L

FPS = 30.0
CHANGE = 0.10              # flag a width this much away from the run's median...
CHANGE_S = 2.0             # ...for at least this long
WINDOW_S = 3.0             # rolling median over this


def old_focal(w_px=None):
    if w_px:
        return w_px * (L.row_to_cm(L.REF_ROW) + L.CAM_C) / 58.0
    return 870.0


def widths(rows):
    """Rolling raw width (cm) from xr - xl in BOTH frames -> [(t, cm)]."""
    pts = [(float(r["t"]), float(r["xr"]) - float(r["xl"])) for r in rows
           if r.get("mode") == "BOTH" and r.get("xl") and r.get("xr")]
    out, j = [], 0
    for i, (t, _) in enumerate(pts):
        while pts[j][0] < t - WINDOW_S:
            j += 1
        out.append((t, L.lane_width_cm(st.median(p[1] for p in pts[j:i + 1]))))
    return out


def width_report(path, rows):
    learned = [L.lane_width_cm(float(r["w"])) for r in rows if r.get("w")]
    roll = widths(rows)
    if not learned and not roll:
        return ["   no lane width in the log"]
    lines = []
    if learned:
        lines.append("   learned W -> lane width: median %.1f cm (min %.1f, max %.1f)"
                     % (st.median(learned), min(learned), max(learned)))
    if roll:
        med = st.median(c for _, c in roll)
        lines.append("   both-lanes width (3 s rolling): median %.1f cm" % med)
        start = None
        for t, c in roll + [(1e9, med)]:
            off = abs(c - med) > CHANGE * med
            if off and start is None:
                start, vals = t, [c]
            elif off:
                vals.append(c)
            elif start is not None:
                if t - start >= CHANGE_S and t < 1e9:
                    lines.append("   ! %6.1f-%6.1f s: %.1f-%.1f cm (run median %.1f)"
                                 % (start, t, min(vals), max(vals), med))
                start = None
    return lines


def replay(path):
    try:
        rows = list(csv.DictReader(open(path[:-4] + ".csv")))
    except OSError:
        rows = []
    by_frame = {int(r["frame"]): r for r in rows}
    cap = cv2.VideoCapture(path)
    det = J.JunctionDetectorV2()
    calls = []
    index, w, last_kind = 0, None, None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        r = by_frame.get(index, {})
        if r.get("w"):
            w = float(r["w"])
        if index % 2 == 0:
            kind, cm = det.update(frame)
            if kind in J.OPTIONS:
                C.focal_px = old_focal
                bar_old = J.find_bar(det.info, w)
                C.focal_px = new_focal
                bar_new = J.find_bar(det.info, w)
                if kind != last_kind or bar_old is not None or bar_new is not None:
                    calls.append((float(r.get("t", index / FPS)), kind, cm, w, bar_old, bar_new))
            last_kind = kind
        index += 1
    return path, rows, calls


new_focal = C.focal_px


def fmt_bar(b):
    return "-" if b is None else "%+.0f deg %.0f cm" % (math.degrees(b[0]), b[1])


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines = []
    bar_only = {"old": 0, "new": 0}
    yaw_d, dist_d, mid_d = [], [], []
    for path, rows, calls in results:
        lines.append(path)
        lines += width_report(path, rows)
        shown_t = -1e9
        for t, kind, cm, w, bo, bn in calls:
            half_new = L.lane_width_cm(w) / 2.0
            if bo is not None and bn is None:
                bar_only["old"] += 1
            if bn is not None and bo is None:
                bar_only["new"] += 1
            if bo is not None and bn is not None:
                yaw_d.append(math.degrees(bn[0] - bo[0]))
                dist_d.append(bn[1] - bo[1])
                mid_d.append((bn[1] - half_new) - (bo[1] - 29.0))
            if t - shown_t >= 3.0:                              # one line per junction, not per frame
                mid = ("" if cm is None else "middle from opening: old %.0f cm, new %.0f cm ahead"
                       % (cm + 29 + L.LENS_TO_ROBOT_CENTRE, cm + half_new + L.LENS_TO_ROBOT_CENTRE))
                lines.append("   %6.1f s %-8s width %.1f cm  %s  bar old %s | new %s" % (
                    t, kind, L.lane_width_cm(w), mid, fmt_bar(bo), fmt_bar(bn)))
                shown_t = t
    lines.append("")
    lines.append("Crossing bar found only with the old focal: %d frames, only with the new: %d frames"
                 % (bar_only["old"], bar_only["new"]))
    if yaw_d:
        for name, d in (("bar direction (deg)", yaw_d), ("bar distance (cm)", dist_d),
                        ("junction middle from the bar (cm)", mid_d)):
            d = sorted(d)
            lines.append("%s, new - old: median %+.1f, range %+.1f to %+.1f (%d frames)"
                         % (name, d[len(d) // 2], d[0], d[-1], len(d)))
    text = "\n".join(lines)
    print(text)
    open("replay_width.txt", "w").write(text + "\n")
