# Replay check for the new floor formula (2026-11-02): runs JunctionDetectorV2 on
# every recording with the OLD formula (22 Oct: H 124.8, K 12993, C 18.5 and the
# old cm thresholds) and the NEW one (today's pens, thresholds moved to the same
# image rows), every 2nd frame like the live loop. Lists junction calls that only
# one of them makes, and how the distances change (junction ahead, crossing bar).
#
#   python3 replay_formula.py            all recordings -> replay_formula.txt

import glob
import math
import sys
from multiprocessing import Pool

import cv2

import centre_path as C
import junctions_v2 as J
import lane_lib as L

FPS = 30.0
OLD = dict(CAM_ROW0=124.8, CAM_K=12993.0, CAM_C=18.5, JUNCTION_END_CM=115, CORNER_COMMIT_CM=70,
           DECIDE_CM=110, SCRAP_CHECK_CM=60, BAR_MAX_CM=140, FX_DEFAULT=870.0)
NEW = dict(CAM_ROW0=L.CAM_ROW0, CAM_K=L.CAM_K, CAM_C=L.CAM_C, JUNCTION_END_CM=L.JUNCTION_END_CM,
           CORNER_COMMIT_CM=L.CORNER_COMMIT_CM, DECIDE_CM=J.DECIDE_CM, SCRAP_CHECK_CM=J.SCRAP_CHECK_CM,
           BAR_MAX_CM=J.BAR_MAX_CM, FX_DEFAULT=C.FX_DEFAULT)


def use(values):
    for name, value in values.items():
        for module in (L, J, C):
            if hasattr(module, name):
                setattr(module, name, value)


def frame_times(path):
    try:
        import csv
        with open(path[:-4] + ".csv", newline="") as f:
            rows = list(csv.DictReader(f))
        return ({int(r["frame"]): float(r["t"]) for r in rows},
                {int(r["frame"]): float(r["w"]) for r in rows if r.get("w")})
    except (OSError, KeyError, ValueError):
        return {}, {}


def segments(calls, times):
    """[(frame, kind, cm, bar)] -> [start s, end s, kind, first cm, first bar cm] per run of one kind."""
    out = []
    for frame, kind, cm, bar in calls:
        if out and out[-1][2] == kind and frame - out[-1][5] <= 4:
            out[-1][1] = times.get(frame, frame / FPS)
            out[-1][5] = frame
            if out[-1][4] is None:
                out[-1][4] = bar
        elif kind is not None:
            t = times.get(frame, frame / FPS)
            out.append([t, t, kind, cm, bar, frame])
    return [s[:5] for s in out]


def replay(path):
    times, widths = frame_times(path)
    cap = cv2.VideoCapture(path)
    det = {"old": J.JunctionDetectorV2(), "new": J.JunctionDetectorV2()}
    calls = {"old": [], "new": []}
    real_tape_pieces = J.tape_pieces
    index = 0
    w = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        w = widths.get(index, w)
        if index % 2 == 0:
            pieces = real_tape_pieces(frame)
            J.tape_pieces = lambda f, m=None: pieces
            for name, values in (("old", OLD), ("new", NEW)):
                use(values)
                kind, cm = det[name].update(frame)
                bar = J.find_bar(det[name].info, w) if kind in J.OPTIONS else None
                kind = kind if kind in J.OPTIONS else None
                calls[name].append((index, kind, None if cm is None else round(cm),
                                    None if bar is None else round(bar[1])))
            J.tape_pieces = real_tape_pieces
        index += 1
    use(NEW)
    return path, index, segments(calls["old"], times), segments(calls["new"], times)


def fmt(s):
    return "%6.1f-%6.1f s  %-8s first at %s cm%s" % (s[0], s[1], s[2], s[3],
                                                    "" if s[4] is None else ", bar %s cm" % s[4])


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines = []
    only_o = only_n = 0
    shifts, bar_shifts = [], []
    for path, frames, old, new in results:
        lines.append("%s  (%d frames): old %d calls, new %d calls" % (path, frames, len(old), len(new)))
        for s in old:
            match = [t for t in new if abs(s[0] - t[0]) <= 1.5 and s[2] == t[2]]
            if not match:
                only_o += 1
                lines.append("   only OLD: " + fmt(s))
            else:
                t = match[0]
                if s[3] is not None and t[3] is not None:
                    shifts.append(t[3] - s[3])
                if s[4] is not None and t[4] is not None:
                    bar_shifts.append(t[4] - s[4])
                lines.append("   both:     old " + fmt(s) + "  |  new %s cm%s" % (
                    t[3], "" if t[4] is None else ", bar %s cm" % t[4]))
        for t in new:
            if not any(abs(s[0] - t[0]) <= 1.5 and s[2] == t[2] for s in old):
                only_n += 1
                lines.append("   only NEW: " + fmt(t))
    lines.append("")
    lines.append("Total: %d calls only with the old formula, %d only with the new" % (only_o, only_n))
    if shifts:
        shifts.sort()
        lines.append("Junction distance, new - old: median %+d cm (range %+d to %+d), %d calls"
                     % (shifts[len(shifts) // 2], shifts[0], shifts[-1], len(shifts)))
    if bar_shifts:
        bar_shifts.sort()
        lines.append("Crossing bar distance, new - old: median %+d cm (range %+d to %+d), %d calls"
                     % (bar_shifts[len(bar_shifts) // 2], bar_shifts[0], bar_shifts[-1], len(bar_shifts)))
    text = "\n".join(lines)
    print(text)
    open("replay_formula.txt", "w").write(text + "\n")
