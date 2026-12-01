# Replay check for pooled junction votes (2026-11-04): JunctionDetectorV2 with
# POOLED_VOTES off and on, every 2nd frame; lists the junction calls (plan starts)
# that only one of them makes.
#
#   python3 replay_pooled.py          all recordings -> replay_pooled.txt

import csv
import glob
import sys
from multiprocessing import Pool

import cv2

import junctions_v2 as J


def starts(calls, times):
    out, prev = [], None
    for i, k, cm in calls:
        if k in J.OPTIONS and k != prev:
            out.append((times.get(i, i / 30.0), k, cm))
        prev = k if k in J.OPTIONS else None
    return out


def replay(path):
    try:
        times = {int(r["frame"]): float(r["t"]) for r in csv.DictReader(open(path[:-4] + ".csv"))}
    except (OSError, KeyError, ValueError):
        times = {}
    cap = cv2.VideoCapture(path)
    det = {False: J.JunctionDetectorV2(), True: J.JunctionDetectorV2()}
    calls = {False: [], True: []}
    real = J.tape_pieces
    i = 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if i % 2 == 0:
            pieces = real(fr)
            J.tape_pieces = lambda f, m=None: pieces
            for flag in (False, True):
                J.POOLED_VOTES = flag
                k, cm = det[flag].update(fr)
                calls[flag].append((i, k, cm))
            J.tape_pieces = real
        i += 1
    return path, starts(calls[False], times), starts(calls[True], times)


if __name__ == "__main__":
    paths = sys.argv[1:] or sorted(glob.glob("recordings/*.avi"))
    with Pool(4) as pool:
        results = pool.map(replay, paths, chunksize=1)
    lines, n_new, n_old = [], 0, 0
    for path, old, new in results:
        for t, k, cm in new:
            if not any(abs(t - t2) <= 1.5 for t2, _, _ in old):
                n_new += 1
                lines.append("%s %6.1f s  NEW  %-8s at %s cm" % (path, t, k, cm and round(cm)))
        for t, k, cm in old:
            if not any(abs(t - t2) <= 1.5 for t2, _, _ in new):
                n_old += 1
                lines.append("%s %6.1f s  GONE %-8s at %s cm" % (path, t, k, cm and round(cm)))
    lines.append("%d new junction calls, %d gone" % (n_new, n_old))
    text = "\n".join(lines)
    print(text)
    open("replay_pooled.txt", "w").write(text + "\n")
