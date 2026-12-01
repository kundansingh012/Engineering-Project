# Camera tilt guide: put the camera back at the angle every tuned value in
# lane_lib.py was made with (2026-10-22).
#
# Lay 6 pens ACROSS the floor straight ahead of the robot, 20 cm apart
# (any starting distance), all in view. The rows of the pens fix the
# camera's horizon from their spacing alone (row = H + K / (d + B), fitted),
# so it does not depend on where the pens start or on the tape.
# Target: H = 127.6 from the pen photo of 2026-10-22 (snapshot_32).
#
# (The first version used where the two lanes meet, but hand-laid tape is
# not parallel: one spot read 117 while the whole track read ~80, run 16:17.)
#
#   ./stream.sh tilt      open http://<nano-ip>:5000

import signal
from collections import deque

import cv2
import numpy as np

import lane_lib as L
from stream_view import StreamView

signal.signal(signal.SIGINT, signal.default_int_handler)

TARGET_H = 127.6           # horizon from the 2026-10-22 pen photo (snapshot_32)
TARGET_X = 279.0           # where the line of pen middles meets that horizon (snapshot_32; 258 on 23 Oct 16:02)
OK_X_PX = 12               # left / right aim within this = OK (coarse: depends on how straight the pens lie)
TARGET_PEN_ROWS = [465.0, 345.5, 292.5, 257.0, 236.0, 218.5]   # its pens, nearest first
OK_PX = 5                  # within this = OK (~0.3 deg)
PEN_SPACING_CM = 20.0
MISSED_FRAMES = 30         # keep the reading through this many frames (~1 s) without 6 pens


def pen_rows(frame):
    """Rows of the pens across the middle of the image, nearest first."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    band = hsv[150:480, 180:460]
    coloured = (band[:, :, 1] > 90) & (band[:, :, 2] > 60)
    rows = np.where(coloured.sum(axis=1) > 25)[0] + 150
    groups = []
    for r in rows:
        if groups and r - groups[-1][-1] <= 3:
            groups[-1].append(r)
        else:
            groups.append([r])
    # the 6 nearest only: a bag or trousers beyond the pens also counts as "coloured"
    # (30 Oct: "found 7"). If a pen is missing, fit_horizon's error check rejects the fit.
    return sorted((float(np.mean(g)) for g in groups if len(g) >= 3), reverse=True)[:6]


def pen_aim_x(frame, rows, horizon):
    """Column where the line through the pens' middles reaches the horizon: which way
    the camera points (the pens must lie straight ahead of the robot). None if unclear."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    coloured = (hsv[:, :, 1] > 90) & (hsv[:, :, 2] > 60)
    pts = []
    for r in rows:
        r = int(round(r))
        cols = coloured[r - 3:r + 4, 60:580].sum(axis=0) > 0
        # the pen = the longest coloured run (gaps of up to 12 px between its colours),
        # not lane tape that happens to cross the same row
        best, start, gap = None, None, 0
        for x in range(len(cols) + 1):
            if x < len(cols) and cols[x]:
                start = x if start is None else start
                gap = 0
            elif start is not None:
                gap += 1
                if gap > 12 or x == len(cols):
                    end = x - gap
                    if best is None or end - start > best[1] - best[0]:
                        best = (start, end)
                    start, gap = None, 0
        if best is not None and best[1] - best[0] >= 30:
            pts.append((r, 60 + (best[0] + best[1]) / 2.0))
    if len(pts) < 5:
        return None
    for _ in range(2):                                   # drop the worst point if it is off the line
        ys = np.array([p[0] for p in pts]); xs = np.array([p[1] for p in pts])
        a, b = np.polyfit(ys, xs, 1)
        res = np.abs(a * ys + b - xs)
        if res.max() <= 15 or len(pts) <= 4:
            break
        pts.pop(int(np.argmax(res)))
    return float(a * horizon + b)


def fit_horizon(rows):
    """Fits row = H + K / (d + B) to pens 20 cm apart; returns (H, max error px)."""

    d = np.arange(len(rows)) * PEN_SPACING_CM
    best = None
    for b in np.arange(5.0, 150.0, 0.5):
        a = np.column_stack([np.ones(len(rows)), 1.0 / (d + b)])
        h, k = np.linalg.lstsq(a, np.array(rows), rcond=-1)[0]
        err = float(np.max(np.abs(a.dot([h, k]) - rows)))
        if best is None or err < best[1]:
            best = (float(h), err)
    return best


if __name__ == "__main__":
    cap = L.open_camera("0")
    server = StreamView(["Snapshot"], title="Camera tilt guide (pens)")
    server.start()
    recent = deque(maxlen=10)          # median of the last 10 fits: a steady number
    recent_x = deque(maxlen=10)
    frame_count = 0
    missed = 0

    try:
        while True:
            frame = L.read_frame(cap)
            if frame is None:
                break
            frame_count += 1

            for name in server.pressed():
                if name == "Snapshot":
                    path = L.save_snapshot(frame, "tilt")
                    server.status["message"] = "Saved " + path.name

            rows = pen_rows(frame)
            missed = 0 if len(rows) == 6 else missed + 1    # far pens are thin: they flicker out
            if frame_count % 3 == 0 and len(rows) == 6:     # the fit is slow-ish: every 3rd frame
                h, err = fit_horizon(rows)
                if err < 4.0:
                    recent.append(h)
                    x = pen_aim_x(frame, rows, h)
                    if x is not None:
                        recent_x.append(x)

            view = frame.copy()
            for r in TARGET_PEN_ROWS:                        # yesterday's pens (if laid the same way)
                cv2.line(view, (0, int(r)), (60, int(r)), (0, 255, 0), 2)
                cv2.line(view, (L.FRAME_W - 60, int(r)), (L.FRAME_W, int(r)), (0, 255, 0), 2)
            for r in rows:
                cv2.line(view, (180, int(r)), (460, int(r)), (0, 255, 255), 1)

            if missed >= MISSED_FRAMES:
                text, colour = "Need 6 pens in view (found %d)" % len(rows), (0, 165, 255)
                recent.clear()
                recent_x.clear()
            elif not recent:
                text, colour = "Measuring...", (0, 255, 255)
            else:
                diff = float(np.median(recent)) - TARGET_H
                if abs(diff) <= OK_PX:
                    text, colour = "OK - camera angle matches (%+.0f px)" % diff, (0, 255, 0)
                elif diff > 0:
                    text, colour = "TILT CAMERA DOWN  (%.0f px)" % diff, (0, 0, 255)
                else:
                    text, colour = "TILT CAMERA UP  (%.0f px)" % -diff, (0, 0, 255)
            aim = ""
            if missed < MISSED_FRAMES and recent_x:
                dx = float(np.median(recent_x)) - TARGET_X
                if abs(dx) <= OK_X_PX:
                    aim, aim_colour = "Left/right aim OK (%+.0f px)" % dx, (0, 255, 0)
                elif dx > 0:                                 # pens drift right: camera points too far left
                    aim, aim_colour = "TURN CAMERA RIGHT  (%.0f px)" % dx, (0, 0, 255)
                else:
                    aim, aim_colour = "TURN CAMERA LEFT  (%.0f px)" % -dx, (0, 0, 255)
                cv2.putText(view, aim, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, aim_colour, 2)
            server.status["message"] = text + (" | " + aim if aim else "")
            cv2.putText(view, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
            server.set_frame(view)

    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
