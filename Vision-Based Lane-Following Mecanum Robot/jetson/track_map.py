# 2D map of the track (2026-11-04, step 1: display only - nothing is decided from it).
#
# Every few frames the blue tape seen by the camera is straightened onto the floor
# (cv2.warpPerspective with the floor calibration: cm_to_row + FOCAL_PX, as the
# bird's-eye panel) and placed on a world grid at the robot's pose from wheel
# odometry (x, y, heading). Grid cells that saw tape MAP_MIN_HITS times are drawn
# as tape. The robot is drawn as an arrow and its path as a line.
#
#   tmap = TrackMap()
#   tmap.add(blue_mask, odo.x, odo.y, odo.th)     every MAP_EVERY frames, when not turning fast
#   tmap.trail(odo.x, odo.y)                      every frame
#   panel = tmap.draw(odo.x, odo.y, odo.th)       BGR image MAP_PX x MAP_PX
#   tmap.save("maps/map_<time>")         -> map_<time>.png (picture) + map_<time>.npz (data)
#   tmap.load("maps/map_<time>.npz")      the robot must then start on the START SPOT, facing
#                                         the same way as when that map was started
#
# (5 Nov) The map's own frame starts at (0, 0, 0) where mapping is first switched on: the
# start spot. Mark it on the floor (any tape but blue) and always start a map there.
#
# Odometry drifts (mostly while turning), so after a lap the map is only roughly
# closed; step 2 will correct the pose at junctions seen before.

import math

import cv2
import numpy as np

from lane_lib import CAM_C, CENTRE_X, FOCAL_PX, LENS_TO_ROBOT_CENTRE, cm_to_row

MAP_SIZE_CM = 4000.0       # the map covers this much each way (40 m x 40 m), the start in the middle
                           # (5 Nov: was 20 m - the uni track went past the edge)
MAP_CM_PER_CELL = 2.5      # grid resolution
MAP_PX = 480               # panel size on the page
MAP_MIN_HITS = 2           # a cell is drawn as tape after this many sightings
LOCAL_NEAR_CM = 58.0       # floor used: from the robot centre this far ahead...
LOCAL_FAR_CM = 160.0       # ...to this far (further away the floor formula is coarse)
LOCAL_HALF_CM = 70.0       # ...and this far to each side
LOCAL_CM_PER_PX = 2.0      # resolution of the straightened local view
MAX_TURN_RATE = 0.35       # rad/s: no map update while turning faster (the picture smears)
SNAP_MAX_DEG = 15.0        # (5 Nov) right-angle track: a straight lane within this of a multiple of 90 deg
SNAP_GAIN = 0.15           # ...pulls the MAP heading this share of the way there per check


def _floor_to_image(x, y):
    """Floor point (cm from the robot centre: x forward, y left) -> image (col, row)."""
    ahead = x - LENS_TO_ROBOT_CENTRE
    return CENTRE_X - y * FOCAL_PX / (ahead + CAM_C), cm_to_row(ahead)


class TrackMap:

    def __init__(self):
        self.pose = None          # (x, y, th) of the map's own pose (odometry + heading snaps)
        self.last_odo = None
        self.base = None          # direction (rad) of the first straight: the track's right angles
        self.snaps = 0
        self.cells = int(MAP_SIZE_CM / MAP_CM_PER_CELL)
        self.hits = np.zeros((self.cells, self.cells), np.uint8)
        self.path = []
        # image -> local floor view (rows = forward, cols = sideways), cm per pixel LOCAL_CM_PER_PX
        self.local_w = int(2 * LOCAL_HALF_CM / LOCAL_CM_PER_PX)
        self.local_h = int((LOCAL_FAR_CM - LOCAL_NEAR_CM) / LOCAL_CM_PER_PX)
        floor = [(LOCAL_NEAR_CM + 5, LOCAL_HALF_CM - 20), (LOCAL_NEAR_CM + 5, -LOCAL_HALF_CM + 20),
                 (LOCAL_FAR_CM - 5, LOCAL_HALF_CM - 20), (LOCAL_FAR_CM - 5, -LOCAL_HALF_CM + 20)]
        src = np.float32([_floor_to_image(x, y) for x, y in floor])
        dst = np.float32([self._local_px(x, y) for x, y in floor])
        self.warp = cv2.getPerspectiveTransform(src, dst)
        # floor position (robot frame, cm) of every local pixel, for the transform to the world
        cols, rows = np.meshgrid(np.arange(self.local_w), np.arange(self.local_h))
        self.lx = LOCAL_FAR_CM - (rows + 0.5) * LOCAL_CM_PER_PX
        self.ly = LOCAL_HALF_CM - (cols + 0.5) * LOCAL_CM_PER_PX

    def _local_px(self, x, y):
        return ((LOCAL_HALF_CM - y) / LOCAL_CM_PER_PX, (LOCAL_FAR_CM - x) / LOCAL_CM_PER_PX)

    def _cell(self, wx, wy):
        """World cm -> grid (col, row); x to the right of the panel, y up."""
        return (self.cells / 2.0 + wx / MAP_CM_PER_CELL, self.cells / 2.0 - wy / MAP_CM_PER_CELL)

    def clear(self):
        self.hits[:] = 0
        self.path = []
        self.box = None
        self.pose = self.last_odo = self.base = None
        self.snaps = 0

    def follow(self, x, y, th):
        """Odometry pose -> the map's own pose: the same moves (forward, sideways, turn) applied
        to the map heading, which snap() keeps square to the track. The first call is the start
        spot: map pose (0, 0, 0). Returns (x, y, th)."""
        if self.pose is None:
            self.pose, self.last_odo = (0.0, 0.0, 0.0), (x, y, th)
            return self.pose
        ox, oy, oth = self.last_odo
        c, s = math.cos(oth), math.sin(oth)
        fwd, side = c * (x - ox) + s * (y - oy), -s * (x - ox) + c * (y - oy)
        dth = math.atan2(math.sin(th - oth), math.cos(th - oth))
        mx, my, mth = self.pose
        mid = mth + dth / 2.0
        mx += fwd * math.cos(mid) - side * math.sin(mid)
        my += fwd * math.sin(mid) + side * math.cos(mid)
        self.pose, self.last_odo = (mx, my, mth + dth), (x, y, th)
        return self.pose

    def snap(self, lane_deg):
        """(5 Nov) Straight lanes in view at lane_deg (robot frame, from the tape shape): the track's
        straights are at right angles, so the map heading is pulled to the nearest one. Run 5 Nov:
        every turn added a few degrees and the lanes came out doubled."""
        if self.pose is None:
            return
        mx, my, mth = self.pose
        lane = mth + math.radians(lane_deg)                       # the lane's direction on the map
        if self.base is None:
            self.base = lane
            return
        quarter = math.pi / 2
        k = round((lane - self.base) / quarter)
        err = math.atan2(math.sin(self.base + k * quarter - lane), math.cos(self.base + k * quarter - lane))
        if abs(math.degrees(err)) <= SNAP_MAX_DEG:
            self.pose = (mx, my, mth + SNAP_GAIN * err)
            self.snaps += 1

    def add(self, blue, x, y, th):
        """blue: blue tape mask of the camera image; x, y (cm), th (rad): odometry pose."""
        local = cv2.warpPerspective(blue, self.warp, (self.local_w, self.local_h), flags=cv2.INTER_NEAREST)
        on = local > 0
        if not on.any():
            return
        lx, ly = self.lx[on], self.ly[on]
        c, s = math.cos(th), math.sin(th)
        wx = x + c * lx - s * ly
        wy = y + s * lx + c * ly
        col, row = self._cell(wx, wy)
        col = col.astype(np.int32)
        row = row.astype(np.int32)
        ok = (col >= 0) & (col < self.cells) & (row >= 0) & (row < self.cells)
        cells = np.unique(row[ok] * self.cells + col[ok])          # one hit per cell per update
        flat = self.hits.reshape(-1)
        flat[cells] = np.minimum(flat[cells].astype(np.int16) + 1, 255).astype(np.uint8)
        if len(cells):
            rws, cls = cells // self.cells, cells % self.cells
            self._grow(cls.min(), rws.min(), cls.max(), rws.max())

    def _grow(self, c0, r0, c1, r1):
        """Bounding box (cols, rows) of everything seen, so drawing only touches that part."""
        b = getattr(self, "box", None)
        self.box = (int(c0), int(r0), int(c1), int(r1)) if b is None else \
            (min(b[0], int(c0)), min(b[1], int(r0)), max(b[2], int(c1)), max(b[3], int(r1)))

    def trail(self, x, y):
        if not self.path or math.hypot(x - self.path[-1][0], y - self.path[-1][1]) >= 5.0:
            self.path.append((x, y))

    def image(self, box=None):
        """The map (or the part box = (c0, r0, c1, r1)): grey floor, blue tape."""
        c0, r0, c1, r1 = box if box else (0, 0, self.cells - 1, self.cells - 1)
        hits = self.hits[r0:r1 + 1, c0:c1 + 1]
        img = np.full(hits.shape + (3,), 60, np.uint8)
        img[hits >= MAP_MIN_HITS] = (255, 120, 0)
        return img

    def draw(self, x, y, th, size=MAP_PX):
        """The part of the map that has been seen (square, with a margin), robot and path on it."""
        cx, cy = self._cell(x, y)
        c0, r0, c1, r1 = getattr(self, "box", None) or (int(cx), int(cy), int(cx), int(cy))
        c0, r0, c1, r1 = min(c0, int(cx)), min(r0, int(cy)), max(c1, int(cx)), max(r1, int(cy))
        half = max(c1 - c0, r1 - r0, int(200 / MAP_CM_PER_CELL)) // 2 + int(40 / MAP_CM_PER_CELL)
        mx, my = (c0 + c1) // 2, (r0 + r1) // 2
        x0, y0 = max(mx - half, 0), max(my - half, 0)
        x1, y1 = min(mx + half, self.cells - 1), min(my + half, self.cells - 1)
        img = self.image((x0, y0, x1, y1))
        if len(self.path) >= 2:
            pts = np.int32([self._cell(px, py) for px, py in self.path]) - [x0, y0]
            cv2.polylines(img, [pts], False, (0, 200, 255), 1)
        sx, sy = self._cell(0, 0)                                            # the start spot
        cv2.drawMarker(img, (int(sx) - x0, int(sy) - y0), (255, 255, 255), cv2.MARKER_CROSS, 9, 1)
        tip = self._cell(x + 25 * math.cos(th), y + 25 * math.sin(th))
        cv2.circle(img, (int(cx) - x0, int(cy) - y0), 5, (0, 255, 0), -1)
        cv2.arrowedLine(img, (int(cx) - x0, int(cy) - y0), (int(tip[0]) - x0, int(tip[1]) - y0), (0, 255, 0), 2,
                        tipLength=0.4)
        side_cm = img.shape[1] * MAP_CM_PER_CELL
        img = cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA)
        cv2.putText(img, "map %.1f m wide  (x %.0f, y %.0f cm, %.0f deg)" % (side_cm / 100.0, x, y, math.degrees(th)),
                    (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        return img

    def save(self, path):
        """path without extension -> <path>.png (the seen part) + <path>.npz (all data, for load())."""
        path = str(path)
        box = getattr(self, "box", None)
        if box is not None:
            cv2.imwrite(path + ".png", self.image(box))
        np.savez_compressed(path + ".npz", hits=self.hits, path=np.array(self.path, np.float32).reshape(-1, 2),
                            base=np.float64(np.nan if self.base is None else self.base),
                            box=np.int32(box if box is not None else (-1, -1, -1, -1)),
                            cm_per_cell=np.float64(MAP_CM_PER_CELL))

    def load(self, path):
        """A map saved by save(). The robot is then taken to be on the start spot (0, 0, 0): the
        map pose starts there at the next follow()."""
        d = np.load(str(path))
        if float(d["cm_per_cell"]) != MAP_CM_PER_CELL or d["hits"].shape != self.hits.shape:
            raise ValueError("map saved with a different grid")
        self.hits = d["hits"].copy()
        self.path = [tuple(p) for p in d["path"]]
        self.base = None if np.isnan(float(d["base"])) else float(d["base"])
        b = tuple(int(v) for v in d["box"])
        self.box = None if b[0] < 0 else b
        self.pose = self.last_odo = None
        self.snaps = 0


def straight_lane_deg(info, w_px=None):
    """(5 Nov) Direction (deg, robot frame, + = left) of the lanes when BOTH are in view, straight,
    and agree within 6 deg; None otherwise. From the tape dots on the floor (pixel_to_robot) and
    a straight-line fit (principal direction)."""
    from centre_path import pixel_to_robot
    angles = []
    for side in ("left", "right"):
        p = info.get(side) if info else None
        if p is None or p.get("bend") != "straight" or len(p.get("dots", [])) < 6:
            return None
        pts = np.array([q for q in (pixel_to_robot(x, y, w_px) for x, y in p["dots"]) if q is not None])
        if len(pts) < 6 or np.ptp(pts[:, 0]) < 30:
            return None
        pts = pts - pts.mean(axis=0)
        _, _, vt = np.linalg.svd(pts, full_matrices=False)
        dx, dy = vt[0]
        if dx < 0:
            dx, dy = -dx, -dy
        angles.append(math.degrees(math.atan2(dy, dx)))
    if abs(angles[0] - angles[1]) > 6.0 or abs(angles[0]) > 25.0:
        return None
    return (angles[0] + angles[1]) / 2.0
