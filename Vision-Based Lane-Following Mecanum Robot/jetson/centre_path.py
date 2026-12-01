# Centre-path following: the lane centre seen by the camera is remembered as
# a trail of points on the floor ("breadcrumbs"), the robot's own position is
# tracked with wheel odometry, and the robot steers to a point on that trail
# a fixed distance ahead (pure pursuit). It keeps following the remembered
# centre where the camera cannot see (the last ~1 m before a corner), and it
# cannot swing between the two lanes, because it steers by the path, not by
# whichever lane is in view.
#
# Frames (all in cm / rad):
#   robot frame: x forward, y to the LEFT, from the robot's centre (turning point)
#   world frame: fixed, where the robot was when the pose was last reset
#
#   odo = Odometry();       odo.update(mega.measured, dt)        every control tick
#   path = CentrePath();    path.add(odo, *pixel_to_robot(xc, REF_ROW, w_px))   when the centre is trusted
#   target = path.target(odo)  -> (x, y) in the robot frame or None
#   wz = pursuit_wz(target, vx)
#
# Uses only lane_lib (calibration, forward_kinematics); lane_lib is unchanged.

import math
from collections import deque

import cv2
import numpy as np

from lane_lib import (CAM_C, CENTRE_X, FOCAL_PX, LANE_WIDTH_CM, lane_width_cm, LENS_TO_ROBOT_CENTRE, MAX_WZ, REF_ROW, cm_to_row,
                      forward_kinematics, row_to_cm)

# ---------------- settings ----------------

FX_DEFAULT = FOCAL_PX      # px, horizontal focal length (lane_lib.FOCAL_PX since 2 Nov)
PATH_SPACING_CM = 5.0      # a new breadcrumb only when this far from the last one
PATH_MAX_POINTS = 80       # ~4 m of path
PATH_BEHIND_CM = 20.0      # breadcrumbs further behind the robot than this are dropped
LOOKAHEAD_CM = 65.0        # steer towards the breadcrumb about this far from the robot centre
                           # (3 Nov: was 45. With the true floor formula the camera sees nothing
                           # nearer than 55 cm from the robot centre, so 45 only ever picked old
                           # straight breadcrumbs and corners started late. 65 = the same floor
                           # point the old "45" really was.)
TARGET_MIN_AHEAD_CM = 8.0  # a target must be at least this far in front of the robot


# ============================================================
# ODOMETRY: robot pose from the measured wheel speeds
# ============================================================

class Odometry:
    """Pose (x, y in cm, th in rad) in the world frame, integrated from the
    Mega's measured wheel rpm. Mecanum wheels slip when rotating, so the
    heading drifts over long distances; the path is short (a few metres)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.x = self.y = self.th = 0.0
        self.distance_cm = 0.0     # total forward distance driven (for logging)

    def update(self, rpm, dt):
        vx, vy, wz = forward_kinematics(rpm)               # m/s, m/s, rad/s (robot frame)
        th_mid = self.th + wz * dt / 2                     # midpoint heading: better on arcs
        self.x += 100 * (vx * math.cos(th_mid) - vy * math.sin(th_mid)) * dt
        self.y += 100 * (vx * math.sin(th_mid) + vy * math.cos(th_mid)) * dt
        self.th += wz * dt
        self.distance_cm += 100 * abs(vx) * dt

    def to_world(self, rx, ry):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + c * rx - s * ry, self.y + s * rx + c * ry

    def to_robot(self, wx, wy):
        dx, dy = wx - self.x, wy - self.y
        c, s = math.cos(self.th), math.sin(self.th)
        return c * dx + s * dy, -s * dx + c * dy


# ============================================================
# CAMERA PIXEL <-> FLOOR POINT (robot frame)
# ============================================================

def focal_px(w_px=None):
    """Horizontal focal length. Until 2 Nov it was worked out from W assuming the lanes are
    58 cm apart; now it is the camera's own (FOCAL_PX), so the lane width can be measured."""

    return FX_DEFAULT


def pixel_to_robot(x_px, row, w_px=None):
    """Image point on the floor -> (x forward, y left) in cm from the robot centre.
    CENTRE_X is the column that is straight ahead of the robot."""

    ahead = row_to_cm(row)                                 # from the lens
    if ahead is None:
        return None
    lateral = -(x_px - CENTRE_X) * (ahead + CAM_C) / focal_px(w_px)
    return ahead + LENS_TO_ROBOT_CENTRE, lateral


def robot_to_pixel(rx, ry, w_px=None):
    """(x forward, y left) from the robot centre -> image (x_px, row), or None if not visible."""

    ahead = rx - LENS_TO_ROBOT_CENTRE
    if ahead < 18.0:                                       # closer than this is below the image
        return None
    x_px = CENTRE_X - ry * focal_px(w_px) / (ahead + CAM_C)
    return int(round(x_px)), int(round(cm_to_row(ahead)))


# ============================================================
# THE PATH: breadcrumbs of the lane centre, in the world frame
# ============================================================

class CentrePath:

    def __init__(self):
        self.points = deque(maxlen=PATH_MAX_POINTS)        # (wx, wy) in the world frame

    def clear(self):
        self.points.clear()

    def add(self, odo, rx, ry):
        """Adds the centre point seen at (rx, ry) in the robot frame, if far enough from the last one."""

        wx, wy = odo.to_world(rx, ry)
        if self.points and math.hypot(wx - self.points[-1][0], wy - self.points[-1][1]) < PATH_SPACING_CM:
            return
        self.points.append((wx, wy))

    def prune(self, odo):
        """Drops breadcrumbs that are well behind the robot."""

        while self.points and odo.to_robot(*self.points[0])[0] < -PATH_BEHIND_CM:
            self.points.popleft()

    def target(self, odo, lookahead=LOOKAHEAD_CM):
        """The breadcrumb to steer to, in the robot frame: the first one (along
        the path) that is at least `lookahead` away and in front of the robot,
        else the last one in front. None if the path has nothing in front."""

        ahead = [odo.to_robot(*p) for p in self.points]
        ahead = [p for p in ahead if p[0] > TARGET_MIN_AHEAD_CM]
        if not ahead:
            return None
        for p in ahead:
            if math.hypot(*p) >= lookahead:
                return p
        return ahead[-1]

    def remaining_cm(self, odo):
        """Length of the path still in front of the robot (cm)."""

        ahead = [odo.to_robot(*p) for p in self.points]
        ahead = [p for p in ahead if p[0] > TARGET_MIN_AHEAD_CM]
        if not ahead:
            return 0.0
        return math.hypot(*ahead[0]) + sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(ahead, ahead[1:]))


def pursuit_wz(target, vx):
    """Pure pursuit: the turn rate (rad/s) that drives an arc through target
    (robot frame, cm) at forward speed vx (m/s). Clipped to +-MAX_WZ."""

    tx, ty = target
    d2 = tx * tx + ty * ty
    if d2 < 1.0:
        return 0.0
    curvature = 2.0 * ty / d2                              # 1/cm, > 0 = turn left
    return float(np.clip(curvature * vx * 100.0, -MAX_WZ, MAX_WZ))


def draw_path(vis, path, odo, target, w_px=None):
    """Breadcrumbs (magenta dots) and the steering target (big circle) on the camera view."""

    for p in path.points:
        px = robot_to_pixel(*odo.to_robot(*p), w_px=w_px)
        if px is not None and 0 <= px[0] < vis.shape[1] and 0 <= px[1] < vis.shape[0]:
            cv2.circle(vis, px, 3, (255, 0, 255), -1)
    if target is not None:
        px = robot_to_pixel(*target, w_px=w_px)
        if px is not None and 0 <= px[0] < vis.shape[1] and 0 <= px[1] < vis.shape[0]:
            cv2.circle(vis, px, 10, (255, 0, 255), 3)
    return vis


# ============================================================
# v2.1: CURVED CENTRE LINE FROM THE TAPE SHAPE
# Each lane's dots (find_junction info) -> floor points in order along the
# tape -> shifted LANE_WIDTH_CM/2 at right angles to the tape (to the right
# of the left lane, to the left of the right lane). Right on straights AND
# curves, also from one lane - unlike "lane +- W/2" in pixels on one row.
# ============================================================

CHAIN_GAP_CM = 25.0        # max floor gap between two consecutive dots of one tape
CENTRE_KEEP_SIDE = True    # 4 Nov: a relabelled tape keeps its centre on the side that continues the path (False = off)
CURVE_MIN_POINTS = 4       # fewer centre points than this = not used
CURVE_MAX_CM = 250.0       # centre points further than this (or absurdly to the side) are dropped


def order_along(points):
    """Floor points of one tape -> ordered from the nearest along the tape (greedy chain)."""

    pts = [p for p in points if p is not None]
    if not pts:
        return []
    rest = sorted(pts, key=lambda p: math.hypot(*p))
    chain = [rest.pop(0)]
    while rest:
        last = chain[-1]
        i = min(range(len(rest)), key=lambda k: math.hypot(rest[k][0] - last[0], rest[k][1] - last[1]))
        if math.hypot(rest[i][0] - last[0], rest[i][1] - last[1]) > CHAIN_GAP_CM:
            break
        chain.append(rest.pop(i))
    return chain


def thin(chain, spacing=PATH_SPACING_CM):
    """Keeps points at least `spacing` apart along the chain."""

    out = []
    for p in chain:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= spacing:
            out.append(p)
    return out


def centre_from_tape(dots_px, side, w_px=None):
    """Dots (image px) of the LEFT or RIGHT lane -> centre line points (robot frame, cm), near to far."""

    chain = thin(order_along([pixel_to_robot(x, y, w_px) for x, y in dots_px]))
    if len(chain) < 3:
        return []

    half = lane_width_cm(w_px) / 2.0                     # measured lane width (2 Nov), 58 cm until learned
    centre = []
    for i, (px, py) in enumerate(chain):
        a, b = chain[max(i - 1, 0)], chain[min(i + 1, len(chain) - 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            continue
        nx, ny = -dy / norm, dx / norm                    # unit normal to the LEFT of the travel direction
        s = -half if side == "left" else half             # centre: right of the left lane, left of the right lane
        cx, cy = px + s * nx, py + s * ny
        if 0 < cx < CURVE_MAX_CM and abs(cy) < CURVE_MAX_CM:
            centre.append((cx, cy))

    # light smoothing (3-point average)
    if len(centre) >= 3:
        centre = [centre[0]] + [((centre[i - 1][0] + centre[i][0] + centre[i + 1][0]) / 3.0,
                                 (centre[i - 1][1] + centre[i][1] + centre[i + 1][1]) / 3.0)
                                for i in range(1, len(centre) - 1)] + [centre[-1]]
    return centre


def centre_line(info, w_px=None, previous=None):
    """find_junction() info -> the centre line (robot frame, near to far), or [].
    Both lanes seen: the one that agrees best with the previous path (robot
    frame points), else the longer one. v2.2: picking the longer one flipped
    between lines in an S-curve and made the target jump (run 19:46, 65-71 s)."""

    def disagreement(line):
        """Mean distance from the line's points to the nearest previous path point."""
        return sum(min(math.hypot(px - qx, py - qy) for qx, qy in previous) for px, py in line) / len(line)

    lines = []
    for side in ("left", "right"):
        piece = info.get(side) if info else None
        if piece is not None and piece.get("dots"):
            line = centre_from_tape(piece["dots"], side, w_px)
            if len(line) >= CURVE_MIN_POINTS:
                if CENTRE_KEEP_SIDE and previous:
                    # (4 Nov) the same tape relabelled LEFT <-> RIGHT puts the centre on its other
                    # side, ~a lane width away (run 4 Nov 16:51, 45.9 -> 46.2 s: target (72,-28) ->
                    # (64,21)). With a path to compare, also try the other side of that tape and
                    # keep the one that continues the path.
                    other = centre_from_tape(piece["dots"], "right" if side == "left" else "left", w_px)
                    if len(other) >= CURVE_MIN_POINTS and disagreement(other) < disagreement(line):
                        line = other
                lines.append(line)
    if not lines:
        return []
    if len(lines) == 1 or not previous:
        return max(lines, key=lambda l: math.hypot(l[-1][0] - l[0][0], l[-1][1] - l[0][1]))

    return min(lines, key=disagreement)


def replace_path(path, odo, points_robot):
    """The path becomes the freshly seen centre line (in the world frame)."""

    path.points.clear()
    for rx, ry in points_robot:
        path.points.append(odo.to_world(rx, ry))


def path_side(target):
    """'left' / 'right': which way the path bends at the target (for searches), or None."""

    if target is None or abs(target[1]) < 5.0:
        return None
    return "left" if target[1] > 0 else "right"


class CurveRecovery:
    """v2 search when the path has run out. Like lane_lib.LostRecovery (forward
    until the box is red, rotate until green, repeat), but when it has gone
    SEARCH_FORWARD_CM straight with no tape it turns SEARCH_STEP_DEG towards
    `side` and tries again, instead of giving up. It gives up (the caller then
    asks the user, Auto stays on) after SEARCH_MAX_DEG of turning or
    SEARCH_TOTAL_CM of driving."""

    SEARCH_FORWARD_CM = 30.0   # v2.2: 60 cm blind drove over lanes (run 19:28)
    SEARCH_STEP_DEG = 30.0
    SEARCH_MAX_DEG = 200.0
    SEARCH_TOTAL_CM = 200.0

    def __init__(self, side, vx):
        self.side = side
        self.vx = vx
        self.sign = -1.0 if side == "right" else 1.0      # wz > 0 rotates left
        self.state = "FORWARD"
        self.forward_cm = 0.0      # in the current forward leg
        self.total_cm = 0.0
        self.turned_deg = 0.0
        self.step_until_deg = 0.0
        self.reason = ""

    def step(self, rpm, dt, blocked, lanes_found):
        from lane_lib import TURN_WZ
        vx, _, wz = forward_kinematics(rpm)
        moved = max(vx, 0.0) * dt * 100
        self.forward_cm += moved
        self.total_cm += moved
        self.turned_deg += self.sign * math.degrees(wz * dt)
        rotate = (0.0, 0.0, self.sign * TURN_WZ)

        if self.state in ("DONE", "GAVE_UP"):
            return 0.0, 0.0, 0.0
        if lanes_found:
            self.state = "DONE"
            return 0.0, 0.0, 0.0
        if abs(self.turned_deg) > self.SEARCH_MAX_DEG or self.total_cm > self.SEARCH_TOTAL_CM:
            self.state = "GAVE_UP"
            self.reason = "searched %.0f deg / %.0f cm without finding the lanes" % (self.turned_deg, self.total_cm)
            return 0.0, 0.0, 0.0

        if self.state == "FORWARD":
            if blocked:
                self.state = "ROTATE"                      # tape ahead: rotate until the box is green
                return rotate
            if self.forward_cm > self.SEARCH_FORWARD_CM:
                self.state = "STEP"                        # nothing ahead: turn a step and try again
                self.step_until_deg = self.turned_deg + self.SEARCH_STEP_DEG
                return rotate
            return self.vx, 0.0, 0.0

        if self.state == "ROTATE":
            if not blocked:
                self.state, self.forward_cm = "FORWARD", 0.0
                return self.vx, 0.0, 0.0
            return rotate

        if self.state == "STEP":
            if self.turned_deg >= self.step_until_deg and not blocked:
                self.state, self.forward_cm = "FORWARD", 0.0
                return self.vx, 0.0, 0.0
            return rotate

        return 0.0, 0.0, 0.0

    def describe(self):
        return "SEARCH %s: %s  %.0f cm  %.0f deg" % (self.side.upper(), self.state, self.forward_cm, self.turned_deg)


# ============================================================
# BIRD'S-EYE VIEW (3 Nov, display only)
# The camera image straightened onto the floor with cv2.warpPerspective, using the
# same floor calibration as everything else (cm_to_row + FOCAL_PX), with the robot,
# the guard box, the path and the steering target drawn on top in floor cm.
# Nothing is decided from this picture.
# ============================================================

BEV_CM_PER_PX = 0.6        # panel scale
BEV_W, BEV_H = 160, 480    # panel size: 96 cm across, 288 cm along
BEV_X_MIN = -20.0          # cm from the robot centre at the panel's bottom (shows the robot itself)
ROBOT_HALF_W = 12.0        # cm, half the robot's width
ROBOT_HALF_L = 13.0        # cm, half its length (axles 17 cm apart + wheels)
_bev_matrix = None


def _floor_to_image(x, y):
    """Floor point (cm from the robot centre: x forward, y left) -> image (col, row)."""
    ahead = x - LENS_TO_ROBOT_CENTRE
    return CENTRE_X - y * FOCAL_PX / (ahead + CAM_C), cm_to_row(ahead)


def _floor_to_panel(x, y):
    return (int(round(BEV_W / 2.0 - y / BEV_CM_PER_PX)),
            int(round(BEV_H - 1 - (x - BEV_X_MIN) / BEV_CM_PER_PX)))


def bird_view(frame, points=(), target=None, guard_red=False):
    """Top-down panel (BEV_W x BEV_H) of the floor in front of the robot.
    points / target: path breadcrumbs and the steering target in the robot frame (cm)."""

    global _bev_matrix
    from lane_lib import FRAME_H, GUARD_LEFT, GUARD_RIGHT, GUARD_TOP
    if _bev_matrix is None:
        floor = [(60.0, 30.0), (60.0, -30.0), (230.0, 30.0), (230.0, -30.0)]
        src = np.float32([_floor_to_image(x, y) for x, y in floor])
        dst = np.float32([_floor_to_panel(x, y) for x, y in floor])
        _bev_matrix = cv2.getPerspectiveTransform(src, dst)
    panel = cv2.warpPerspective(frame, _bev_matrix, (BEV_W, BEV_H))

    for d in range(50, 300, 50):                                     # every 50 cm from the robot centre
        r = _floor_to_panel(d, 0)[1]
        cv2.line(panel, (0, r), (6, r), (200, 200, 200), 1)
        cv2.putText(panel, str(d), (8, r + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (200, 200, 200), 1)

    # guard box on the floor (same rows / columns as the image box)
    corners = []
    for row, col in ((FRAME_H - 1, GUARD_LEFT), (FRAME_H - 1, GUARD_RIGHT), (GUARD_TOP, GUARD_RIGHT), (GUARD_TOP, GUARD_LEFT)):
        ahead = row_to_cm(row)
        y = (CENTRE_X - col) * (ahead + CAM_C) / FOCAL_PX
        corners.append(_floor_to_panel(ahead + LENS_TO_ROBOT_CENTRE, y))
    cv2.polylines(panel, [np.int32(corners)], True, (0, 0, 255) if guard_red else (0, 200, 0), 1)

    # the robot and its camera
    a = _floor_to_panel(ROBOT_HALF_L, ROBOT_HALF_W)
    b = _floor_to_panel(-ROBOT_HALF_L, -ROBOT_HALF_W)
    cv2.rectangle(panel, a, b, (255, 255, 0), 1)
    cv2.circle(panel, _floor_to_panel(LENS_TO_ROBOT_CENTRE, 0), 2, (255, 255, 0), -1)

    for p in points:
        cv2.circle(panel, _floor_to_panel(*p), 2, (255, 0, 255), -1)
    if target is not None:
        cv2.circle(panel, _floor_to_panel(*target), 5, (255, 0, 255), 1)
    cv2.putText(panel, "top view", (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    return panel
