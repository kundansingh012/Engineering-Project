# Replay check for a shallower guard box (2026-11-03): the box was rows 380-480
# (36.5-50 cm ahead of the lens); now rows GUARD_TOP_NEW-480 (36.5-42 cm), same width.
# For every recording (every 2nd frame): how often each box is red, how many red
# spells, and what the tape in it is (box_tape: across / left / right).
#
#   python3 replay_guard.py          all recordings -> replay_guard.txt

import collections
import glob
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J
import lane_lib as L

TOPS = (380, 431)


def replay(path):
    cap = cv2.VideoCapture(path)
    stats = {top: collections.Counter() for top in TOPS}
    was = {top: False for top in TOPS}
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index % 2 == 0:
            lanes = L.apply_roi(L.blue_mask(frame))
            for top in TOPS:
                L.GUARD_TOP = top
                red = L.tape_ahead(lanes) >= L.GUARD_COVER
                stats[top]["frames"] += 1
                if red:
                    stats[top]["red"] += 1
                    stats[top][J.box_tape(lanes) or "none"] += 1
                    if not was[top]:
                        stats[top]["spells"] += 1
                was[top] = red
        index += 1
    return path, stats


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    total = {top: collections.Counter() for top in TOPS}
    lines = []
    for path, stats in results:
        parts = []
        for top in TOPS:
            s = stats[top]
            total[top].update(s)
            parts.append("top %d: red %4.1f %% in %3d spells (across %d, left %d, right %d)" % (
                top, 100.0 * s["red"] / max(s["frames"], 1), s["spells"], s["across"], s["left"], s["right"]))
        lines.append("%s  %s" % (path, " | ".join(parts)))
    lines.append("")
    for top in TOPS:
        s = total[top]
        lines.append("ALL top %d: red %.1f %% of frames, %d spells; across %d, left %d, right %d" % (
            top, 100.0 * s["red"] / max(s["frames"], 1), s["spells"], s["across"], s["left"], s["right"]))
    text = "\n".join(lines)
    print(text)
    open("replay_guard.txt", "w").write(text + "\n")
