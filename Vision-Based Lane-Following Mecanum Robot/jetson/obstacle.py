# Obstacle check (2026-11-04): anything on the floor in front of the robot that is not
# floor and not blue tape - other robots, feet, bags. Classical OpenCV, no training.
#
#   1. Corridor: the floor straight ahead of the robot, OBST_HALF_WIDTH_CM to each side,
#      from the nearest visible floor (36.5 cm from the lens) to OBST_FAR_CM. Drawn as a
#      trapezoid on the image with the floor calibration (cm_to_row, FOCAL_PX).
#   2. Floor colour = median Lab colour of the corridor (most of it is floor).
#   3. "Not floor" = Lab distance from that colour > OBST_COLOUR_DIST, or much darker,
#      minus the blue tape (blue_mask, dilated) and its edges.
#   4. Per image row: the share of the corridor that is "not floor". The nearest run of
#      OBST_ROWS rows above OBST_ROW_SHARE = the obstacle's foot; its distance comes
#      from row_to_cm (objects stand on the floor).
#
#   from obstacle import find_obstacle
#   cm, debug = find_obstacle(frame, blue)      cm = None when the corridor is clear

import cv2
import numpy as np

from lane_lib import CAM_C, CENTRE_X, FOCAL_PX, FRAME_H, FRAME_W, cm_to_row, row_to_cm

OBST_HALF_WIDTH_CM = 18.0    # corridor half width (robot ~24 cm wide + 6 cm each side)
OBST_FAR_CM = 110.0          # corridor length, from the lens
OBST_COLOUR_DIST = 28.0      # Lab distance from the floor colour that counts as "not floor"
OBST_CHROMA = 14            # (5 Nov) colour difference (Lab a, b) from the floor that counts
OBST_GLARE_L = 215          # (5 Nov) brighter than this (Lab L) = glare, not used for the floor colour
OBST_LIGHT_WIN = 121        # (5 Nov) half-size pixels: window for the nearby brightness
OBST_DARK_RATIO = 0.80      # (5 Nov) darker than this share of the nearby brightness = object
OBST_EDGE = 40              # (5 Nov) Sobel gradient of L that counts as a sharp edge
OBST_EDGE_NEAR = 15         # ...and this many half-size pixels around it
OBST_DARK = 25               # or this much darker (L channel) than the floor
OBST_ROW_SHARE = 0.30        # share of a corridor row that must be "not floor"
OBST_ROWS = 8                # ...for this many rows in a row (px)

GLARE_FILTER = True         # (4 Nov) ignore brighter-but-same-colour patches (glare); False = off
GLARE_CHROMA = 8.0          # Lab a/b distance below which a brighter patch counts as glare
OBST_ABOVE_PX = 25          # half-size rows checked above the foot (~50 image rows)
OBST_ABOVE_SHARE = 0.45     # ...this share of them must be "not floor" too

_corridor = None


def corridor_mask():
    """Image mask of the corridor in front of the robot (built once)."""
    global _corridor
    if _corridor is None:
        near_row, far_row = FRAME_H - 1, int(round(cm_to_row(OBST_FAR_CM)))
        pts = []
        for row in (near_row, far_row):
            ahead = row_to_cm(row)
            half_px = OBST_HALF_WIDTH_CM * FOCAL_PX / (ahead + CAM_C)
            pts.append((CENTRE_X - half_px, row))
            pts.append((CENTRE_X + half_px, row))
        poly = np.int32([pts[0], pts[1], pts[3], pts[2]])
        _corridor = np.zeros((FRAME_H, FRAME_W), np.uint8)
        cv2.fillPoly(_corridor, [poly], 255)
    return _corridor


def find_obstacle(frame, blue):
    """frame: BGR camera image; blue: blue tape mask (lane_lib.blue_mask).
    Returns (distance_cm from the lens or None, debug mask of "not floor" pixels, full size).
    Works at half size (320x240) on the corridor rows only: ~15 ms on the Nano."""

    corridor = corridor_mask()
    top = int(cm_to_row(OBST_FAR_CM)) // 2 * 2
    ext = max(top - 2 * OBST_ABOVE_PX - 8, 0) // 2 * 2      # also look above the corridor (step 5)
    small = cv2.resize(frame[ext:], None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    inside = corridor[ext::2, ::2] > 0
    tape = cv2.dilate(blue[ext::2, ::2], np.ones((5, 5), np.uint8)) > 0
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.int16)
    # (5 Nov) a light reflection made half the floor very bright: the average floor colour was then
    # a mix and the normal half counted as an obstacle (problem_5). Now only a different COLOUR
    # (a, b) or DARKER than the floor counts; brighter (glare) is floor. The floor's brightness is
    # taken from the pixels that are not glare.
    floor_px = lab[inside & ~tape][::4]
    not_glare = floor_px[floor_px[:, 0] < OBST_GLARE_L]
    floor = np.median(not_glare if len(not_glare) > 50 else floor_px, axis=0)
    chroma = np.sqrt(((lab[:, :, 1:] - floor[1:]) ** 2).sum(axis=2))
    # (5 Nov) "darker" is judged against the NEARBY brightness (a wide blur of L), so a light beam
    # or a dim corner - a slow change across the floor - is lighting, while a sharp dark patch
    # (wheel, shoe, robot) is an object. problem_6: a torch beam on a dark floor.
    light = lab[:, :, 0].astype(np.float32)
    nearby = cv2.blur(light, (OBST_LIGHT_WIN, OBST_LIGHT_WIN))
    # darker than the (non-glare) floor counts only near sharp edges: a black wheel or shoe has
    # them, a dim stretch of floor next to a light beam does not (its edge is a soft gradient)
    gx = cv2.Sobel(light, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(light, cv2.CV_32F, 0, 1, ksize=3)
    edgy = cv2.dilate((cv2.magnitude(gx, gy) > OBST_EDGE).astype(np.uint8), np.ones((OBST_EDGE_NEAR, OBST_EDGE_NEAR), np.uint8)) > 0
    dark = (light < floor[0] - OBST_DARK) & edgy
    not_floor = ((chroma > OBST_CHROMA) | (light < nearby * OBST_DARK_RATIO) | dark) & ~tape
    if GLARE_FILTER:
        # (4 Nov) ceiling-light glare: brighter than the floor but the same colour (replay: most
        # false stops on the uni floor). White things are also "brighter, same colour", so they
        # count only where the colour differs too or they are darker.
        chroma = np.sqrt(((lab[:, :, 1:] - floor[1:]) ** 2).sum(axis=2))
        glare = (lab[:, :, 0] > floor[0]) & (chroma < GLARE_CHROMA)
        not_floor &= ~glare
    odd = cv2.morphologyEx((not_floor & inside).astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    full = np.zeros((FRAME_H, FRAME_W), np.uint8)
    full[ext:] = cv2.resize(odd, (FRAME_W, FRAME_H - ext), interpolation=cv2.INTER_NEAREST)
    width = inside.sum(axis=1)
    share = np.where(width > 0, (odd > 0).sum(axis=1) / np.maximum(width, 1), 0.0)
    run = 0
    need = max(OBST_ROWS // 2, 2)
    for r in range(len(share) - 1, -1, -1):                # from the bottom (nearest) up
        if width[r] == 0:
            continue
        run = run + 1 if share[r] >= OBST_ROW_SHARE else 0
        if run < need:
            continue
        # 5. (4 Nov) something standing up continues ABOVE its foot (shoe -> leg, wheel -> robot);
        # a flat mark on the floor (a light floor strip, run 4 Nov 18:11) has floor again above it
        cols = np.flatnonzero((odd[r:r + need] > 0).any(axis=0))
        above = not_floor[max(r - OBST_ABOVE_PX, 0):max(r - 2, 0), cols]
        if above.size and above.mean() >= OBST_ABOVE_SHARE:
            return row_to_cm(ext + 2 * (r + need - 1)), full
        full[ext + 2 * r:ext + 2 * (r + need)] = 0         # flat: not an obstacle (and not drawn)
        run = 0
    return None, full


def draw_obstacle(vis, cm, odd=None):
    """Corridor outline (yellow = clear, red = obstacle) and the obstacle's distance."""
    contours, _ = cv2.findContours(corridor_mask(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    colour = (0, 0, 255) if cm is not None else (0, 255, 255)
    cv2.drawContours(vis, contours, -1, colour, 1)
    if odd is not None:
        vis[odd > 0] = (vis[odd > 0] * 0.5 + np.array([0, 0, 255]) * 0.5).astype(np.uint8)
    if cm is not None:
        row = int(round(cm_to_row(cm)))
        cv2.line(vis, (CENTRE_X - 60, row), (CENTRE_X + 60, row), (0, 0, 255), 2)
        cv2.putText(vis, "OBSTACLE %.0f cm" % cm, (CENTRE_X - 80, row - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 0, 255), 2)
    return vis
