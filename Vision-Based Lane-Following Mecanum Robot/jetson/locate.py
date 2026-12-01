# Finding the robot on a saved map (2026-11-05, "auto locating").
#
# While the robot drives, the tape it sees is collected into a small local map (LocalScan)
# in the ODOMETRY frame (the same straightening as track_map.py). Every so often this
# local map is fitted onto the saved map with cv2.matchTemplate (normalised correlation)
# for a set of rotations, on 5 cm grids with the saved map blurred so a few cm of error
# still match. The best fit gives the rotation + shift from odometry to the map, so
# the robot's pose on the map. It is only accepted when that fit is clearly better than
# the best fit somewhere else on the map (the uni track has many similar squares).
#
#   scan = LocalScan(); scan.add(blue, odo.x, odo.y, odo.th)      every few frames
#   result = locate(tmap, scan, odo.x, odo.y, odo.th)             -> dict or None
#   result["pose"] = (x, y, th) on the map, result["sure"] = True/False

import math

import cv2
import numpy as np

import track_map as M

CELL_CM = 5.0              # matching grid
SCAN_SIZE_CM = 800.0       # local map grid: 8 x 8 m around the robot
SCAN_WINDOW_CM = 500.0     # tape seen over the last this much driving
SCAN_MIN_PATH_CM = 250.0   # drive at least this far before trying (one straight is not enough)
ROT_FINE_DEG = (-6, -3, 0, 3, 6)   # tried around each right-angle rotation
BLUR_CM = 10.0             # the saved map is blurred this much (tolerance)
SURE_RATIO = 1.15          # best fit / best fit elsewhere (> SECOND_AWAY_CM away) to accept
SECOND_AWAY_CM = 80.0
MIN_SCORE = 0.45           # and at least this good


class LocalScan:
    """Tape seen over the last SCAN_WINDOW_CM of driving, in the odometry frame. Kept as floor
    points (sampled) with the distance driven when seen; locate() grids them around the robot."""

    def __init__(self):
        self.tm = M.TrackMap()                                  # reuse the straightening only
        self.points = []                                        # (driven cm, xs array, ys array)
        self.path_cm = 0.0
        self.last = None
        self.lanes = []                                         # (driven cm, lane direction rad)

    def add(self, blue, x, y, th):
        if self.last is not None:
            self.path_cm += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        local = cv2.warpPerspective(blue, self.tm.warp, (self.tm.local_w, self.tm.local_h), flags=cv2.INTER_NEAREST)
        on = local > 0
        if on.any():
            lx, ly = self.tm.lx[on][::2], self.tm.ly[on][::2]
            c, s = math.cos(th), math.sin(th)
            self.points.append((self.path_cm, x + c * lx - s * ly, y + s * lx + c * ly))
        keep = self.path_cm - SCAN_WINDOW_CM
        self.points = [p for p in self.points if p[0] >= keep]
        self.lanes = [l for l in self.lanes if l[0] >= keep]

    def note_lane(self, th_odo, lane_deg):
        """A straight-lane direction seen at this odometry heading (for the rotations to try)."""
        self.lanes.append((self.path_cm, th_odo + math.radians(lane_deg)))

    def ready(self):
        return self.path_cm >= SCAN_MIN_PATH_CM and len(self.points) >= 20

    def grid(self, x, y):
        """Hit counts on a CELL_CM grid centred on the robot (x, y), and the robot's cell."""
        n = int(SCAN_SIZE_CM / CELL_CM)
        hits = np.zeros((n, n), np.uint16)
        for _, xs, ys in self.points:
            col = (n / 2.0 + (xs - x) / CELL_CM).astype(np.int32)
            row = (n / 2.0 - (ys - y) / CELL_CM).astype(np.int32)
            ok = (col >= 0) & (col < n) & (row >= 0) & (row < n)
            cells = np.unique(row[ok] * n + col[ok])
            hits.reshape(-1)[cells] += 1
        return hits, (n / 2.0, n / 2.0)


def _map_grid(tmap):
    """The saved map on a CELL_CM grid (max-pooled), blurred; plus how to go back to map cm."""
    k = int(round(CELL_CM / M.MAP_CM_PER_CELL))
    c0, r0, c1, r1 = tmap.box
    hits = (tmap.hits[r0:r1 + 1, c0:c1 + 1] >= M.MAP_MIN_HITS).astype(np.uint8)
    h, w = hits.shape[0] // k * k, hits.shape[1] // k * k
    small = hits[:h, :w].reshape(h // k, k, w // k, k).max(axis=(1, 3)).astype(np.float32)
    pad = int(SCAN_SIZE_CM / CELL_CM / 2)
    small = cv2.copyMakeBorder(small, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=0)
    blur = int(BLUR_CM / CELL_CM) * 2 + 1
    small = cv2.GaussianBlur(small, (blur, blur), 0)
    # map cm of grid cell (col, row):
    x_of = lambda col: ((col - pad) * k + c0 - tmap.cells / 2.0 + k / 2.0) * M.MAP_CM_PER_CELL
    y_of = lambda row: -((row - pad) * k + r0 - tmap.cells / 2.0 + k / 2.0) * M.MAP_CM_PER_CELL
    return small, x_of, y_of


def _rotations(tmap, scan):
    """Rotations (rad, odometry -> map) to try: the scan's straights onto the map's right angles."""
    base = tmap.base if tmap.base is not None else 0.0
    if scan.lanes:
        a = np.array([l[1] for l in scan.lanes])
        lane = math.atan2(np.mean(np.sin(4 * a)), np.mean(np.cos(4 * a))) / 4      # right-angle mean
    else:
        lane = 0.0
    out = []
    for k in range(4):
        for d in ROT_FINE_DEG:
            out.append(base - lane + k * math.pi / 2 + math.radians(d))
    return out


def locate(tmap, scan, x, y, th):
    """Fit the scan onto the saved map. Returns dict(pose=(x, y, th) on the map, score, second,
    sure) or None. x, y, th: the robot's odometry pose now."""
    if getattr(tmap, "box", None) is None or not scan.ready():
        return None
    big, x_of, y_of = _map_grid(tmap)
    hits, (rc, rr) = scan.grid(x, y)
    rows, cols = np.nonzero(hits >= 2)
    if len(rows) < 100:
        return None
    r0, r1, c0, c1 = rows.min(), rows.max(), cols.min(), cols.max()
    patch = (hits[r0:r1 + 1, c0:c1 + 1] >= 2).astype(np.float32)
    rc, rr = rc - c0, rr - r0
    best = None
    peaks = []
    for rot in _rotations(tmap, scan):
        # rotate the patch about its centre by rot (map = rotated odometry); image y points down
        h, w = patch.shape
        cx, cy = w / 2.0, h / 2.0
        A = cv2.getRotationMatrix2D((cx, cy), math.degrees(rot), 1.0)
        cos, sin = abs(A[0, 0]), abs(A[0, 1])
        nw, nh = int(h * sin + w * cos) + 2, int(h * cos + w * sin) + 2
        A[0, 2] += nw / 2.0 - cx
        A[1, 2] += nh / 2.0 - cy
        tpl = cv2.warpAffine(patch, A, (nw, nh), flags=cv2.INTER_LINEAR)
        if tpl.shape[0] >= big.shape[0] or tpl.shape[1] >= big.shape[1]:
            continue
        res = cv2.matchTemplate(big, tpl, cv2.TM_CCORR_NORMED)
        rx = A[0, 0] * rc + A[0, 1] * rr + A[0, 2]               # robot in the rotated patch
        ry = A[1, 0] * rc + A[1, 1] * rr + A[1, 2]
        # the two best places for this rotation, at least SECOND_AWAY_CM apart
        work = res.copy()
        away = int(SECOND_AWAY_CM / CELL_CM)
        for _ in range(2):
            _, score, _, loc = cv2.minMaxLoc(work)
            mx, my = x_of(loc[0] + rx), y_of(loc[1] + ry)
            peaks.append((score, mx, my, rot))
            if best is None or score > best[0]:
                best = (score, mx, my, rot)
            cv2.circle(work, loc, away, -1.0, -1)
    if best is None:
        return None
    score, mx, my, rot = best
    second = max([p[0] for p in peaks if math.hypot(p[1] - mx, p[2] - my) > SECOND_AWAY_CM] + [1e-6])
    sure = score >= MIN_SCORE and score / second >= SURE_RATIO
    return {"pose": (mx, my, th + rot), "score": score, "second": second, "sure": sure}


TRAJ_WINDOW_CM = 1200.0    # the robot's own path over this much driving is checked against the roads
TRAJ_MIN_CM = 600.0        # ...at least this much of it
ROAD_CM = 25.0             # a path point within this of the map's roads (its recorded path) is "on the road"
ON_ROAD_SURE = 0.90        # located: this share of the recent path on the roads...
ON_ROAD_MARGIN = 0.15      # ...and this much better than any other candidate
SAME_CM, SAME_DEG = 40.0, 5.0


class Locator:
    """(5 Nov) The uni track is a grid of similar squares, so a single fit is often a near-tie
    with a look-alike place. Every fit gives a candidate transform odometry -> map. The deciding
    test: the robot's own path over the last TRAJ_WINDOW_CM, put through each candidate, must lie
    on the map's roads (the path recorded while mapping). A look-alike fits for a short stretch
    but not through the next corner. Replay of run 5 Nov 18:09: the right transform put 98 % of
    140-200 s on the roads, the look-alike 59 %."""

    def __init__(self, tmap):
        self.scan = LocalScan()
        self.roads = np.array(tmap.path, np.float32).reshape(-1, 2)
        self.candidates = []       # (rot, sx, sy)
        self.traj = []             # (driven cm, x, y) odometry
        self.located = None
        self.on_road = 0.0

    def note_pose(self, x, y):
        if not self.traj or math.hypot(x - self.traj[-1][1], y - self.traj[-1][2]) >= 10.0:
            self.traj.append((self.scan.path_cm, x, y))
            keep = self.scan.path_cm - TRAJ_WINDOW_CM
            self.traj = [p for p in self.traj if p[0] >= keep]

    @staticmethod
    def _same(a, b):
        d = math.degrees(math.atan2(math.sin(a[0] - b[0]), math.cos(a[0] - b[0])))
        return abs(d) <= SAME_DEG and math.hypot(a[1] - b[1], a[2] - b[2]) <= SAME_CM

    def _on_road(self, t):
        if len(self.roads) == 0 or len(self.traj) < 5:
            return 0.0
        rot, sx, sy = t
        c, s = math.cos(rot), math.sin(rot)
        p = np.array([(x, y) for _, x, y in self.traj], np.float32)
        X, Y = sx + c * p[:, 0] - s * p[:, 1], sy + s * p[:, 0] + c * p[:, 1]
        d2 = (X[:, None] - self.roads[None, :, 0]) ** 2 + (Y[:, None] - self.roads[None, :, 1]) ** 2
        return float((d2.min(axis=1) <= ROAD_CM ** 2).mean())

    def to_map(self, x, y, th):
        """Odometry pose -> map pose with the located transform."""
        rot, sx, sy = self.located
        c, s = math.cos(rot), math.sin(rot)
        return sx + c * x - s * y, sy + s * x + c * y, th + rot

    def attempt(self, tmap, x, y, th):
        """One fit + the road test; returns True when located (now or before)."""
        res = locate(tmap, self.scan, x, y, th)
        if res is not None and res["score"] >= MIN_SCORE:
            mx, my, mth = res["pose"]
            rot = mth - th
            c, s = math.cos(rot), math.sin(rot)
            t = (rot, mx - (c * x - s * y), my - (s * x + c * y))
            self.candidates = [u for u in self.candidates if not self._same(u, t)] + [t]
            self.candidates = self.candidates[-8:]
        driven = self.traj[-1][0] - self.traj[0][0] if len(self.traj) > 1 else 0.0
        if driven < TRAJ_MIN_CM or not self.candidates:
            return self.located is not None
        scored = sorted(((self._on_road(t), t) for t in self.candidates), key=lambda u: -u[0])
        best, t = scored[0]
        other = max([sc for sc, u in scored[1:] if not self._same(u, t)] + [0.0])
        if best >= ON_ROAD_SURE and best - other >= ON_ROAD_MARGIN:
            self.located, self.on_road = t, best
        return self.located is not None
