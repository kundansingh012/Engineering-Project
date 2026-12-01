# Replays JunctionDetectorV2 on recordings with and without INNER_STRAIGHT_CORNER
# (2026-10-29) and lists every confirmed junction call, so the new rule can be
# checked to drop false calls without losing real junctions. Like the live
# loop it looks at every 2nd frame. Output: replay_inner_corner.txt
#
#   python3 replay_min_piece.py                       all recordings
#   python3 replay_min_piece.py recordings/lanes_20261029_135623.avi

import glob
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J

FPS = 30.0
NEW_MIN = J.MIN_LANE_PIECE_CM


def frame_times(path):
    """Frame -> seconds into the run, from the recording's csv (frames do not come at 30 fps)."""
    try:
        import csv
        with open(path[:-4] + ".csv", newline="") as f:
            return {int(r["frame"]): float(r["t"]) for r in csv.DictReader(f)}
    except (OSError, KeyError, ValueError):
        return {}


def segments(calls, times):
    """[(frame, kind, cm)] -> [(start s, end s, kind, first cm)] for runs of the same kind."""
    out = []
    for frame, kind, cm in calls:
        if out and out[-1][2] == kind and frame - out[-1][4] <= 4:
            out[-1][1] = times.get(frame, frame / FPS)
            out[-1][4] = frame
        elif kind is not None:
            t = times.get(frame, frame / FPS)
            out.append([t, t, kind, cm, frame])
    return [(a, b, k, c) for a, b, k, c, _ in out]


def replay(path):
    cap = cv2.VideoCapture(path)
    detectors = {"old": J.JunctionDetectorV2(), "new": J.JunctionDetectorV2()}
    calls = {"old": [], "new": []}
    real_tape_pieces = J.tape_pieces
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index % 2 == 0:
            pieces = real_tape_pieces(frame)
            J.tape_pieces = lambda f, m=None: pieces
            for name, minimum in (("old", 0.0), ("new", 1.0)):
                J.INNER_STRAIGHT_CORNER = bool(minimum)
                kind, cm = detectors[name].update(frame)
                kind = kind if kind in J.OPTIONS else None      # only what makes a junction plan
                calls[name].append((index, kind, None if cm is None else round(cm)))
            J.tape_pieces = real_tape_pieces
        index += 1
    times = frame_times(path)
    return path, index, segments(calls["old"], times), segments(calls["new"], times)


def fmt(seg):
    return "%6.1f-%6.1f s  %-8s first at %s cm" % seg


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines = []
    lost = gone = 0
    for path, frames, old, new in results:
        only_old = [s for s in old if not any(abs(s[0] - t[0]) <= 1.5 and s[2] == t[2] for t in new)]
        only_new = [s for s in new if not any(abs(s[0] - t[0]) <= 1.5 and s[2] == t[2] for t in old)]
        gone += len(only_old)
        lost += len(only_new)
        lines.append("%s  (%d frames): old %d calls, new %d calls" % (path, frames, len(old), len(new)))
        for s in only_old:
            lines.append("   only OLD (dropped by the new rule): " + fmt(s))
        for s in only_new:
            lines.append("   only NEW (added by the new rule):   " + fmt(s))
    lines.append("")
    lines.append("Total: %d calls dropped by the new rule, %d calls added" % (gone, lost))
    text = "\n".join(lines)
    print(text)
    open("replay_inner_corner.txt", "w").write(text + "\n")
