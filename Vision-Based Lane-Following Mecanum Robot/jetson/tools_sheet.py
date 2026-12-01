# usage: sheet.py run t0 t1 n out.jpg  -> contact sheet of n frames between t0 and t1 (csv time)
import csv, sys, cv2, numpy as np
run, t0, t1, n, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
rows = {int(r["frame"]): r for r in csv.DictReader(open("recordings/lanes_%s.csv" % run))}
fr = sorted(f for f, r in rows.items() if t0 <= float(r["t"]) <= t1)
want = set(fr[int(i * (len(fr) - 1) / max(n - 1, 1))] for i in range(n))
cap = cv2.VideoCapture("recordings/lanes_%s.avi" % run); i = 0; ims = []
while True:
    ok, f = cap.read()
    if not ok or i > max(want): break
    if i in want:
        im = cv2.resize(f, (320, 240)); r = rows[i]
        cv2.putText(im, "%.1f %s %s%s" % (float(r["t"]), r["mode"], r["junction"], r["junction_cm"]), (4, 18), 0, 0.5, (0, 0, 255), 2)
        cv2.putText(im, r["drive"][:40], (4, 232), 0, 0.4, (0, 0, 255), 1)
        ims.append(im)
    i += 1
while len(ims) % 4: ims.append(ims[0] * 0)
cv2.imwrite(out, np.vstack([np.hstack(ims[k:k + 4]) for k in range(0, len(ims), 4)]))
