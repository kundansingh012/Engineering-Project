# Home robot (Jetson Nano) - shared functions, copied from Lane_Robot/lane_lib.py.
# The tuned values below are the university robot's; they are re-checked on
# this robot step by step.
# This file grows one step at a time. Every stepN_*.py imports from here,
# so a function written and tested in one step is reused by the later ones.
#
#   Step 1  camera            open_camera(), read_frame(), FpsCounter
#   Step 2  grayscale mask    blue_mask(), apply_roi(), lane_image(), save_snapshot()
#   Step 3  find Xl, Xr       find_tapes(), LaneLabeller, draw_lanes()
#   Step 4  Xc and width W    LaneCentre, draw_centre()
#   Step 5  wheels            row_to_cm(), cm_to_row(), tape_ahead(), draw_guard(),
#                             inverse_kinematics(), Mega, Steering

import time
from pathlib import Path

import cv2
import numpy as np

# ============================================================
# SETTINGS
# ============================================================

FRAME_W = 640
FRAME_H = 480

# Snapshots always go to Home_Robot/snapshots, wherever the script is run from
SNAPSHOT_DIR = Path(__file__).resolve().parent / "snapshots"

# ---------------- Step 2: blue tape threshold ----------------
# Start values from Lab 6 Task B2. Tune with step2_gray_mask.py and paste
# the printed values here.

HSV_MIN = (90, 50, 40)
HSV_MAX = (135, 255, 255)

# Only the floor in front of the robot is used: rows below this fraction
# of the image height (0.5 = bottom half).
ROI_TOP_FRAC = 0.50

OPEN_KERNEL = np.ones((3, 3), np.uint8)
CLOSE_KERNEL = np.ones((5, 5), np.uint8)

# ---------------- Step 3: finding Xl and Xr ----------------
# The camera is low and looks far ahead, so the lane width in pixels
# depends on the row. Xl, Xr (and W in Step 4) are always measured on ONE
# row: REF_ROW. Moving REF_ROW up = looking further ahead.

REF_ROW = 240                # home robot, camera tilted down (2026-10-22). Uni robot: 300

MIN_TAPE_AREA = 120        # px, smaller white blobs are noise
MIN_LANE_ANGLE = 12        # deg from horizontal, flatter tape runs ACROSS the lane
MIN_PAIR_GAP = 100         # px at REF_ROW, two closer pieces are one broken tape
MIN_LEAN = 0.15            # |slope| below this = tape nearly vertical, lean unreliable
REF_BAND = 4               # rows either side of REF_ROW used to read x
NEAR_ROWS = 60             # lean, angle and line come from the tape's nearest 60 rows

# ---------------- Step 4: centre Xc and lane width W ----------------
# All in pixels on REF_ROW.

CENTRE_X = 293             # Xc when centred (avg of snapshots 6-8 at REF_ROW 240; re-check with c in step 4). Uni: 346

W_LEARN_FRAMES = 10        # frames with both lanes needed to learn the first W
W_MIN = 290                # px, a "width" outside these limits is a misread (3 Nov: was 150 = 18 cm.
                           # 290 px = 35 cm at REF_ROW: in a right corner it learned W 188 px = 23 cm from
                           # two parts of the same curved tape and the 25 % rule then kept it there.
                           # Narrowest real lanes seen: home 45 cm = 349 px, uni 30 Oct 322 px)
W_MAX = 650                # px = 80 cm
W_EMA = 0.10               # how fast W follows new measurements once learned
W_MAX_CHANGE = 0.25        # ignore a new width more than 25 % away from W

XC_EMA = 0.50              # smoothing of Xc (1 = none)
LOST_HOLD = 0.5            # s to keep the last Xc after both lanes are lost

# ---------------- Camera: image row <-> distance on the floor ----------------
# Pens on the floor 45..145 cm from the camera face, measured with a tape measure
# (snapshots/tilt_5.png, 2026-11-02, after the tilt guide said OK):
#   row = CAM_ROW0 + CAM_K / (distance_cm + CAM_C)      (max error 1.9 px)
# Only valid for the current camera tilt; re-measure if the camera moves.
# Row 480 = 36.5 cm (nothing closer is visible), row 400 = 46.5 cm, row 240 = 108.5 cm.
# The 22 Oct fit (H 124.8, K 12993, C 18.5, snapshot_32) had the same horizon but read
# every distance ~15-20 cm short: its pens were not measured from the lens.
# Backup: versions/lane_lib_before_formula_2026-11-02.py

CAM_ROW0 = 125.0           # horizon row (infinitely far)
CAM_K = 12245.0
CAM_C = -2.0
LENS_TO_FRONT_AXLE = 10.0  # cm, the camera lens is this far in front of the front wheels
LENS_TO_ROBOT_CENTRE = LENS_TO_FRONT_AXLE + 8.5   # cm; axles are 17 cm apart, the robot turns about the middle
LANE_WIDTH_CM = 58.0       # uni track, tape centre to tape centre (measured 2026-10-22): only the default
                           # until W is learned - after that lane_width_cm(W) is used (2 Nov)
FOCAL_PX = 870.0           # px, the camera's horizontal focal length (2 Nov): uni recordings 22-29 Oct
                           # had W 467-484 px at REF_ROW (106.5 cm) for the 58 cm track. A property of
                           # the camera and the 640x480 mode, not of the track.

# ---------------- Step 5: never drive over tape ----------------
# A box on the floor straight ahead of the robot (bottom-middle of the image).
# If blue tape is in enough of its columns, the robot is about to cross a
# tape - any tape: a lane, a junction, another path - and must not go forward.

GUARD_TOP = 431            # top row of the box: 42 cm ahead of the lens (bottom row 36.5 cm) (higher up = stops earlier)
                           # (3 Nov: was 380 = 50 cm; with true distances there are already ~35 cm of
                           # unseen floor between the robot's front and the box. Width unchanged.)
GUARD_LEFT = 20            # box columns: the image is only 27-37 cm wide there and the robot
GUARD_RIGHT = 620          #   is ~24 cm wide, so the box covers nearly all of it (2026-10-22)
GUARD_COVER = 0.20         # blocked when tape is in at least 20 % of the box's columns
GUARD_SIDE = 0.65          # tape mostly in one half of the box = a lane at that side (slide away)

# ---------------- Junctions and corners (from how the tapes bend) ----------------
# Each tape piece is checked at its far end: does it bend left, bend right,
# or go straight on? (snapshots 26-35 and the corner recording, 2026-10-22)
#   left lane bends right / right lane bends left  -> a corner that way (no question),
#     only if the other lane agrees or is out of view
#   left lane bends left AND right lane bends right -> a junction (bend outward): ask
#   only one lane bends outward -> "?": an early corner looks the same as a T
#     opening to one side (corner recording, 14 s), so it is not decided
# Lanes that just end early, or one-sided bends -> "?" (only slows down).
# Far, thin, sideways tape is faint: it is found by its blueness compared
# with the floor around it, not by the fixed HSV range.

JUNCTION_TOP = 190         # rows above are ignored (blue chair wheels, walls); 190 = 190 cm
JUNCTION_MIN_AREA = 60     # px, smaller blue blobs are noise
JUNCTION_END_CM = 128      # (115 before the 2 Nov formula: same image row) a lane ending closer than this = something ahead (straight: ~140 cm)
JUNCTION_CONFIRM = 5       # frames in a row with the same answer before it is reported
FAINT_BLUENESS = 17        # B - mean(G, R), above its local average: tape 25-45, floor below 12
FAINT_BLUR = 41            # px, size of the "local average" window
BEND_PX = 25               # the far end reaches this far past the lane's own line = it bends
BEND_TOP_BAND = 8          # rows at the far end that are checked for a bend
DOT_STEP = 6               # px between the dots drawn along each tape
JUNCTION_MEMORY_CM = 150   # a spotted junction is remembered for this much driving (it leaves the view)

# ---------------- T-junction turn (agreed plan) ----------------
# Drive until the guard box is red, ask Left / Right, creep forward so the
# robot's centre is in the middle of the crossing path, then rotate:
# rotate while the box is red, nudge forward when it is green, and finish
# when the new lanes are found (at least TURN_MIN_DEG, at most TURN_MAX_DEG).

TURN_CREEP_CM = 18.0       # guard stops with the far tape 29 cm from the lens; this puts the centre mid-path
TURN_CREEP_VX = 0.06       # m/s while creeping and nudging
TURN_WZ = 0.45             # rad/s while rotating
TURN_MIN_DEG = 60          # do not finish (or nudge) before this much rotation
TURN_TARGET_DEG = 90
TURN_MAX_DEG = 120         # give up and hand back to manual
TURN_NUDGE_CM = 8.0        # longest forward nudge when the box is green but no lanes yet
TURN_NUDGE_EVERY_DEG = 10  # rotate at least this much between two nudges

# ---------------- Step 5: steering (AUTO) ----------------
# offset (px) -> error = offset / (FRAME_W / 2), clipped to -1..1
# steer = KP * error + KD * d(error)/dt   (clipped to -1..1)
# wz = -MAX_WZ * steer   (offset > 0 = lane centre to the right = turn right)
# vx = LANE_VX * (1 - STEER_SLOWDOWN * |steer|)

LANE_VX = 0.15             # m/s on a straight (default of the Speed slider on the page)
LANE_VX_JUNCTION = 0.10    # m/s while something is spotted ahead (2/3 of the speed)
SLIDE_VY = 0.06            # m/s sideways, away from a lane tape at the side of the guard box
CORNER_COMMIT_CM = 85      # (70 before the 2 Nov formula: same spot on the floor) start the corner step (straight on, then turn) this close to the corner
MAX_WZ = 0.8               # rad/s at full steer
STEER_KP = 1.0
STEER_KD = 0.15
STEER_D_FILTER = 0.5       # smoothing of the derivative (1 = none)
STEER_SLOWDOWN = 0.6       # slow down in turns
BLOCKED_GIVE_UP = 10.0     # s blocked by tape (turning in place) before AUTO hands back

# ---------------- Step 5: lanes lost / corners, agreed plan ----------------
# Lost in AUTO, or a corner was spotted and both lanes are no longer seen
# together: no steering by one lane (inside a corner the lanes are not
# parallel, so lane +- W/2 is wrong and the robot swings - run 17:56).
# Go straight on slowly until the guard box is red, rotate towards the
# corner (or the last steering direction) until it is green, go forward
# again, ... until BOTH lanes are seen steadily. Left and right corners.

LOST_FORWARD_MAX_CM = 150  # forward without the box going red or lanes coming back -> give up
                           # (a corner is spotted ~150 cm ahead, and it goes straight on until the tape)
LOST_MAX_DEG = 180         # total rotation -> give up
LOST_STEER_SIDE = 0.15     # |steer| above this sets the "last steering direction"
FOUND_TICKS = 3            # both lanes seen this many control ticks in a row = lanes found again


# ============================================================
# STEP 1: CAMERA
# ============================================================

def open_camera(source="0"):
    """Webcam index ("0", "1", ...) or a video file path -> cv2.VideoCapture."""

    if str(source).isdigit():
        # On the Nano the default (GStreamer) backend ignores the size and
        # gives 1920x1080, which squashes the image when resized to 4:3.
        # V4L2 + MJPG gives a real 640x480 at 30 fps.
        cap = cv2.VideoCapture(int(source), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    else:
        cap = cv2.VideoCapture(source)

    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera / video: {source}")

    return cap


def read_frame(cap):
    """Next frame resized to FRAME_W x FRAME_H, or None at the end of a video."""

    ok, frame = cap.read()

    if not ok:
        return None

    # Centre-crop to 4:3 first (e.g. a 16:9 video) so the image is not squashed
    h, w = frame.shape[:2]
    if w * FRAME_H > h * FRAME_W:
        new_w = h * FRAME_W // FRAME_H
        x0 = (w - new_w) // 2
        frame = frame[:, x0:x0 + new_w]
    elif w * FRAME_H < h * FRAME_W:
        new_h = w * FRAME_H // FRAME_W
        y0 = (h - new_h) // 2
        frame = frame[y0:y0 + new_h, :]

    if frame.shape[1] != FRAME_W or frame.shape[0] != FRAME_H:
        frame = cv2.resize(frame, (FRAME_W, FRAME_H))

    return frame


class FpsCounter:
    """Frames per second, averaged over the last second."""

    def __init__(self):
        self.count = 0
        self.start = time.time()
        self.fps = 0.0

    def tick(self):
        self.count += 1
        elapsed = time.time() - self.start

        if elapsed >= 1.0:
            self.fps = self.count / elapsed
            self.count = 0
            self.start = time.time()

        return self.fps


def save_snapshot(image, prefix="snapshot"):
    """Saves image as snapshots/<prefix>_<n>.png and returns the full path."""

    SNAPSHOT_DIR.mkdir(exist_ok=True)

    n = 1
    while (SNAPSHOT_DIR / f"{prefix}_{n}.png").exists():
        n += 1

    path = SNAPSHOT_DIR / f"{prefix}_{n}.png"
    cv2.imwrite(str(path), image)

    return path


# Recordings of the raw camera frames, replayable with --source <file>.avi
RECORD_DIR = Path(__file__).resolve().parent / "recordings"
RECORD_FPS = 30.0          # the Nano's webcam gives 29.9 fps with V4L2 + MJPG


def start_recording(prefix="track"):
    """Opens recordings/<prefix>_<date>_<time>.avi; returns (writer, path)."""

    RECORD_DIR.mkdir(exist_ok=True)
    path = RECORD_DIR / time.strftime(prefix + "_%Y%m%d_%H%M%S.avi")
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), RECORD_FPS, (FRAME_W, FRAME_H))

    if not writer.isOpened():
        raise RuntimeError(f"Could not open video writer: {path}")

    print("Recording to", path)
    return writer, path


def stop_recording(writer, path, frames):
    writer.release()
    print(f"Stopped recording: {path} ({frames} frames, {frames / RECORD_FPS:.0f} s)")


# ============================================================
# STEP 2: GRAYSCALE LANE IMAGE (heat-shrink method, Lab 4 B3/B4)
# ============================================================
# The heat shrink was found with an HSV threshold: the object became white
# (255) and everything else black (0). The same is done for the blue tape.
#
# Why not cv2.cvtColor(frame, COLOR_BGR2GRAY)? Grayscale is
# 0.299 R + 0.587 G + 0.114 B, so blue tape comes out DARK, often darker
# than the floor. The HSV mask is the grayscale image we want instead:
# tape bright, floor dark.

def blue_mask(frame, hsv_min=HSV_MIN, hsv_max=HSV_MAX):
    """BGR frame -> single-channel image, blue tape 255, everything else 0."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(hsv_min), np.array(hsv_max))

    # remove small specks, then fill small gaps in the tape (Lab 6 B2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, OPEN_KERNEL, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, CLOSE_KERNEL, iterations=2)

    return mask


def apply_roi(mask, roi_top_frac=ROI_TOP_FRAC):
    """Blacks out everything above the floor region in front of the robot."""

    out = mask.copy()
    out[:int(mask.shape[0] * roi_top_frac), :] = 0

    return out


def lane_image(frame, hsv_min=HSV_MIN, hsv_max=HSV_MAX, roi_top_frac=ROI_TOP_FRAC):
    """Full Step 2 pipeline: frame -> tape bright, floor dark, ROI only."""

    return apply_roi(blue_mask(frame, hsv_min, hsv_max), roi_top_frac)


# ============================================================
# STEP 3: FIND THE TAPES AND LABEL THEM LEFT / RIGHT
# ============================================================
# Each white blob in the lane image is one piece of tape (like each heat
# shrink was one contour in Lab 4). For every blob:
#
#   x_ref  : where the tape crosses REF_ROW. If the tape leaves the image
#            before reaching REF_ROW, a straight line fitted to its pixels
#            (x = slope * y + b) is extended to REF_ROW.
#   slope  : dx/dy. Seen from the robot the LEFT lane leans "/" (slope < 0)
#            and the RIGHT lane leans "\" (slope > 0).
#   angle  : 90 deg = tape running away from the robot, 0 deg = tape running
#            across the image (robot facing a corner). Those are not lanes.
#
# slope, angle and the line come from the NEAR part of the tape only (its
# lowest NEAR_ROWS rows in the image). On a curve the far part bends
# sideways; fitting one straight line to the whole tape would average the
# bend in and give a wrong lean, or a flat angle that looks like CROSS.

def find_tapes(lanes, ref_row=REF_ROW):
    """Lane image -> list of tape dicts, biggest first."""

    count, labels, stats, _ = cv2.connectedComponentsWithStats(lanes, connectivity=8)

    tapes = []

    for i in range(1, count):               # label 0 is the background

        area = stats[i, cv2.CC_STAT_AREA]

        if area < MIN_TAPE_AREA:
            continue

        ys, xs = np.nonzero(labels == i)

        # the part of the tape nearest the robot = lowest rows in the image
        near_part = ys >= ys.max() - NEAR_ROWS
        near_xs, near_ys = xs[near_part], ys[near_part]

        # direction of the tape, 0 = horizontal, 90 = vertical
        vx, vy, _, _ = cv2.fitLine(np.column_stack([near_xs, near_ys]).astype(np.float32),
                                   cv2.DIST_L2, 0, 0.01, 0.01).flatten()
        angle = float(np.degrees(np.arctan2(abs(vy), abs(vx))))

        # x as a function of y (fine for every tape that is not horizontal)
        if near_ys.max() - near_ys.min() >= 5:
            slope, intercept = np.polyfit(near_ys, near_xs, 1)
        else:
            slope, intercept = 0.0, float(near_xs.mean())

        # x on the reference row: measured if the tape crosses it, else extended.
        # A tape cut off by the image edge on that row is extended too,
        # otherwise its x would be the edge, not the tape centre.
        near = np.abs(ys - ref_row) <= REF_BAND
        cut_by_edge = np.any(near) and (xs[near].min() <= 1 or xs[near].max() >= lanes.shape[1] - 2)

        if np.any(near) and not cut_by_edge:
            x_ref = float(xs[near].mean())
            measured = True
        else:
            x_ref = float(slope * ref_row + intercept)
            measured = False

        tapes.append({
            "area": int(area),
            "angle": angle,
            "slope": float(slope),
            "intercept": float(intercept),
            "x_ref": x_ref,
            "measured": measured,          # False = extended from the fitted line
            "y_top": int(ys.min()),
            "y_bottom": int(ys.max()),
            "is_lane": angle >= MIN_LANE_ANGLE,
        })

    tapes.sort(key=lambda t: t["area"], reverse=True)

    return tapes


def lean_side(tape):
    """'L' if the tape leans "/", 'R' if it leans "\\", None if nearly vertical.

    Any tape on the floor that passes to the LEFT of the robot leans "/" in
    the image, and one that passes to the RIGHT leans "\\". This depends on
    which side of the robot the tape is, not on where it is in the image, so
    it stays correct while the robot turns (the image slides sideways in a
    turn, which fools a rule based on image position).
    """

    if abs(tape["slope"]) < MIN_LEAN:
        return None

    return "L" if tape["slope"] < 0 else "R"


class LaneLabeller:
    """Decides which tape is the LEFT lane and which is the RIGHT lane.

    The lean of each tape decides first ("/" = LEFT, "\\" = RIGHT):
      two lanes, opposite leans -> the "/" one is LEFT, the "\\" one is RIGHT
      two lanes, same lean      -> both are on one side (a corner); the bigger
                                   one is that lane, the other is ignored
      one lane                  -> its lean
    Memory is the tie-breaker, only for a nearly vertical tape whose lean is
    unclear: it is whichever lane it is closer to, using where the lanes were
    last seen. The robot is started with both lanes visible, so this memory
    exists from the first frame.

    While only one lane is seen, the memory of the other one is moved by the
    same amount, so the two memories stay one lane-width apart.
    """

    def __init__(self):
        self.xl = None          # last known Xl at REF_ROW
        self.xr = None          # last known Xr at REF_ROW

    def reset(self):
        self.xl = None
        self.xr = None

    def side_of(self, tape):
        """'L' or 'R': the lean first, memory only when the lean is unclear."""

        side = lean_side(tape)

        if side is not None:
            return side

        if self.xl is not None and self.xr is not None:
            return "L" if abs(tape["x_ref"] - self.xl) <= abs(tape["x_ref"] - self.xr) else "R"

        # no lean and no memory: side of the image
        return "L" if tape["x_ref"] < FRAME_W / 2 else "R"

    def update(self, tapes):
        """Returns (left_tape or None, right_tape or None)."""

        lanes = [t for t in tapes if t["is_lane"]][:2]       # two biggest lane-like blobs

        # two pieces very close together are one broken tape -> keep the bigger
        if len(lanes) == 2 and abs(lanes[0]["x_ref"] - lanes[1]["x_ref"]) < MIN_PAIR_GAP:
            lanes = lanes[:1]

        left = right = None

        if len(lanes) == 2:
            sides = [self.side_of(t) for t in lanes]

            if sides[0] != sides[1]:
                # one on each side: label each by its side
                for tape, side in zip(lanes, sides):
                    if side == "L":
                        left = tape
                    else:
                        right = tape
            else:
                # both on the same side (corner): keep the bigger one only
                lanes = lanes[:1]

        if len(lanes) == 1:
            if self.side_of(lanes[0]) == "L":
                left = lanes[0]
            else:
                right = lanes[0]

        # ---------------- memory ----------------
        if left is not None and right is not None:
            self.xl, self.xr = left["x_ref"], right["x_ref"]

        elif left is not None:
            if self.xl is not None and self.xr is not None:
                self.xr += left["x_ref"] - self.xl
            self.xl = left["x_ref"]

        elif right is not None:
            if self.xl is not None and self.xr is not None:
                self.xl += right["x_ref"] - self.xr
            self.xr = right["x_ref"]

        return left, right


LEFT_COLOUR = (255, 120, 0)       # blue
RIGHT_COLOUR = (0, 0, 255)        # red
CROSS_COLOUR = (160, 160, 160)    # grey


def draw_lanes(frame, tapes, left, right, labeller, ref_row=REF_ROW):
    """Camera view with the reference row, each tape's line and its L / R label."""

    vis = frame.copy()
    h, w = vis.shape[:2]

    cv2.line(vis, (0, ref_row), (w, ref_row), (0, 255, 255), 1)
    cv2.putText(vis, "REF_ROW", (w - 95, ref_row - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    for tape in tapes:

        if tape is left:
            colour, name = LEFT_COLOUR, "L"
        elif tape is right:
            colour, name = RIGHT_COLOUR, "R"
        elif not tape["is_lane"]:
            colour, name = CROSS_COLOUR, "CROSS"
        else:
            colour, name = CROSS_COLOUR, "?"

        # fitted line, from the top of the tape down to REF_ROW / the tape bottom
        y1 = min(tape["y_top"], ref_row)
        y2 = max(tape["y_bottom"], ref_row)
        p1 = (int(tape["slope"] * y1 + tape["intercept"]), y1)
        p2 = (int(tape["slope"] * y2 + tape["intercept"]), y2)

        if tape["is_lane"]:
            cv2.line(vis, p1, p2, colour, 2)

        x = int(np.clip(tape["x_ref"], 0, w - 1))
        cv2.circle(vis, (x, ref_row), 7, colour, -1 if tape["measured"] else 2)
        cv2.putText(vis, f"{name} {tape['x_ref']:.0f}", (min(max(x - 30, 5), w - 110), ref_row + 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)

    # remembered position of a lane that is not seen this frame (hollow, thin)
    if left is None and labeller.xl is not None:
        x = int(np.clip(labeller.xl, 0, w - 1))
        cv2.circle(vis, (x, ref_row), 10, LEFT_COLOUR, 1)
    if right is None and labeller.xr is not None:
        x = int(np.clip(labeller.xr, 0, w - 1))
        cv2.circle(vis, (x, ref_row), 10, RIGHT_COLOUR, 1)

    xl = "-" if left is None else f"{left['x_ref']:.0f}"
    xr = "-" if right is None else f"{right['x_ref']:.0f}"
    cv2.putText(vis, f"Xl={xl}  Xr={xr}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    return vis


# ============================================================
# STEP 4: LANE CENTRE Xc AND LANE WIDTH W
# ============================================================
# Both lanes seen   : Xc = (Xl + Xr) / 2      and W is (re)measured = Xr - Xl
# Only left seen    : Xc = Xl + W / 2         (W frozen)
# Only right seen   : Xc = Xr - W / 2         (W frozen)
# Neither seen      : keep the last Xc for LOST_HOLD seconds, then LOST
#
# A lane "measured" on REF_ROW is trusted more than one whose x was extended
# from its fitted line (it left the image, or is cut by the edge): on a curve
# the extension is only approximate. So W is only learned when BOTH are
# measured, and when one is measured and the other extended, Xc comes from
# the measured one +- W/2.

class LaneCentre:

    def __init__(self):
        self.w = None                 # lane width, px on REF_ROW (None until learned)
        self.learn_samples = []       # widths collected before W is known
        self.xc = None                # lane centre, px on REF_ROW (smoothed)
        self.mode = "LOST"            # BOTH / LEFT / RIGHT / HOLD / LOST / LEARN_W
        self.last_seen_time = 0.0

    def reset_width(self):
        self.w = None
        self.learn_samples = []

    def _learn_width(self, width):
        if not W_MIN <= width <= W_MAX:
            return

        if self.w is None:
            # first W: average of the first frames with both lanes
            self.learn_samples.append(width)
            if len(self.learn_samples) >= W_LEARN_FRAMES:
                self.w = float(np.median(self.learn_samples))

        elif abs(width - self.w) <= W_MAX_CHANGE * self.w:
            self.w = (1.0 - W_EMA) * self.w + W_EMA * width

    def update(self, left, right, now=None):
        """left / right tapes from LaneLabeller -> Xc (px) or None when LOST."""

        now = time.time() if now is None else now

        left_ok = left is not None and left["measured"]
        right_ok = right is not None and right["measured"]

        xc = None
        mode = "LOST"

        if left is not None and right is not None and left_ok and right_ok:
            self._learn_width(right["x_ref"] - left["x_ref"])
            xc, mode = (left["x_ref"] + right["x_ref"]) / 2.0, "BOTH"

        elif self.w is None:
            # cannot use one lane before W is known
            if left is not None and right is not None:
                xc, mode = (left["x_ref"] + right["x_ref"]) / 2.0, "LEARN_W"
            else:
                mode = "LEARN_W"

        elif left_ok or (left is not None and right is None):
            xc, mode = left["x_ref"] + self.w / 2.0, "LEFT"

        elif right_ok or (right is not None and left is None):
            xc, mode = right["x_ref"] - self.w / 2.0, "RIGHT"

        elif left is not None and right is not None:
            # both seen, both only extended: plain average
            xc, mode = (left["x_ref"] + right["x_ref"]) / 2.0, "BOTH"

        if xc is not None:
            self.last_seen_time = now
            self.xc = xc if self.xc is None else (1.0 - XC_EMA) * self.xc + XC_EMA * xc
            self.mode = mode

        elif self.xc is not None and now - self.last_seen_time <= LOST_HOLD and self.mode != "LEARN_W":
            self.mode = "HOLD"                   # keep the last Xc for a moment

        else:
            self.xc = None
            self.mode = mode if mode == "LEARN_W" else "LOST"

        return self.xc

    def offset(self, centre_x=None):
        """Xc - CENTRE_X in px: positive = lane centre is to the RIGHT of the robot."""

        centre_x = CENTRE_X if centre_x is None else centre_x

        return None if self.xc is None else self.xc - centre_x


MODE_COLOURS = {"BOTH": (0, 255, 0), "LEFT": (255, 120, 0), "RIGHT": (0, 0, 255),
                "HOLD": (0, 200, 255), "LOST": (0, 0, 200), "LEARN_W": (255, 255, 255)}


def draw_centre(vis, centre, ref_row=REF_ROW, centre_x=None):
    """Adds Xc, the robot centre line, W and the mode to a draw_lanes() view."""

    centre_x = CENTRE_X if centre_x is None else centre_x
    h, w = vis.shape[:2]
    colour = MODE_COLOURS.get(centre.mode, (255, 255, 255))

    # robot centre: where Xc should be when the robot is centred
    cv2.line(vis, (int(centre_x), ref_row - 40), (int(centre_x), h - 1), (255, 0, 255), 2)

    if centre.xc is not None:
        xc = int(np.clip(centre.xc, 0, w - 1))
        cv2.drawMarker(vis, (xc, ref_row), (0, 255, 255), cv2.MARKER_TRIANGLE_DOWN, 26, 3)
        cv2.arrowedLine(vis, (int(centre_x), ref_row + 50), (xc, ref_row + 50), (0, 255, 255), 2, tipLength=0.2)

        # lane width bar, W/2 either side of Xc
        if centre.w is not None:
            a = int(np.clip(centre.xc - centre.w / 2, 0, w - 1))
            b = int(np.clip(centre.xc + centre.w / 2, 0, w - 1))
            cv2.line(vis, (a, ref_row - 20), (b, ref_row - 20), (0, 255, 255), 1)

    w_text = "learning" if centre.w is None else f"{centre.w:.0f}px"
    if centre.w is None:
        w_text += f" {len(centre.learn_samples)}/{W_LEARN_FRAMES}"

    offset = centre.offset(centre_x)
    xc_text = "-" if centre.xc is None else f"{centre.xc:.0f}"
    off_text = "-" if offset is None else f"{offset:+.0f}px"

    cv2.putText(vis, f"{centre.mode}", (10, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
    cv2.putText(vis, f"Xc={xc_text}  W={w_text}  offset={off_text}", (10, 92),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    return vis


# ============================================================
# STEP 5: WHEELS (inverse kinematics + serial link to the Mega)
# Same formulas and message as step0_keyboard_drive.py (Lab 8 Task A3).
# ============================================================

MEGA_PORT = "/dev/ttyACM0"
MEGA_BAUD = 115200

WHEEL_RADIUS = 0.0373      # r, metres
LX = 0.08595               # half the front-rear wheel axis length, metres
LY = 0.099                 # half the left-right wheel axis length, metres
ROT_SCALE = 1.124           # real rotation / encoder rotation: the mecanum rollers slip when it
                           # spins (turn_test.py, 2026-10-23: 361.5 deg by encoders = ~406 real)


def row_to_cm(row):
    """Image row -> distance on the floor ahead of the camera lens (cm); None above the horizon."""

    if row <= CAM_ROW0:
        return None
    return CAM_K / (row - CAM_ROW0) - CAM_C


def lane_width_cm(w_px):
    """Real lane width (cm, tape centre to tape centre) from the learned W (px at REF_ROW);
    LANE_WIDTH_CM while W is not learned yet. Home 2 Nov: W 413 px -> 51 cm."""

    if not w_px:
        return LANE_WIDTH_CM
    return w_px * (row_to_cm(REF_ROW) + CAM_C) / FOCAL_PX


def cm_to_row(distance_cm):
    """Distance ahead of the camera lens (cm) -> image row."""

    return CAM_ROW0 + CAM_K / (distance_cm + CAM_C)


def tape_ahead(lanes):
    """Fraction (0..1) of the no-cross box's columns that contain tape."""

    box = lanes[GUARD_TOP:, GUARD_LEFT:GUARD_RIGHT]
    return float(np.count_nonzero(box.any(axis=0))) / box.shape[1]


def tape_side(lanes):
    """'left' / 'right' when the tape in the guard box is mostly in that half
    (a lane at the side), None when it is spread across (tape ahead) or absent."""

    box = lanes[GUARD_TOP:, GUARD_LEFT:GUARD_RIGHT].any(axis=0)
    total = np.count_nonzero(box)
    if total == 0:
        return None
    half = box.shape[0] // 2
    left = np.count_nonzero(box[:half]) / float(total)
    if left >= GUARD_SIDE:
        return "left"
    if left <= 1 - GUARD_SIDE:
        return "right"
    return None


def draw_guard(vis, cover):
    """Draws the no-cross box: green = clear, red = tape ahead (blocked)."""

    blocked = cover >= GUARD_COVER
    colour = (0, 0, 255) if blocked else (0, 200, 0)
    cv2.rectangle(vis, (GUARD_LEFT, GUARD_TOP), (GUARD_RIGHT, FRAME_H - 1), colour, 2)
    text = "BLOCKED %.0f%%" % (100 * cover) if blocked else "clear %.0f%%" % (100 * cover)
    cv2.putText(vis, text, (GUARD_LEFT + 6, GUARD_TOP + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
    return vis


def forward_kinematics(rpm):
    """Wheel speeds FL, FR, BL, BR (rpm) -> robot velocity (vx m/s, vy m/s, wz rad/s).
    The inverse of inverse_kinematics(); used for odometry from the measured rpm."""

    w = [r * 2 * np.pi / 60 for r in rpm]          # rad/s
    fl, fr, bl, br = w
    L = LX + LY
    vx = WHEEL_RADIUS * (fl + fr + bl + br) / 4
    vy = WHEEL_RADIUS * (-fl + fr + bl - br) / 4
    wz = WHEEL_RADIUS * (-fl + fr - bl + br) / (4 * L) * ROT_SCALE
    return vx, vy, wz


def inverse_kinematics(vx, vy, wz):
    """Robot velocity (m/s, m/s, rad/s) -> wheel speeds FL, FR, BL, BR in rpm."""

    L = LX + LY
    w = [(vx - vy - L * wz), (vx + vy + L * wz), (vx + vy - L * wz), (vx - vy + L * wz)]
    return [wi / WHEEL_RADIUS * 60 / (2 * np.pi) for wi in w]


class Mega:
    """Serial link to rover_arduino.ino: send rpm targets, read measured rpm.

    The Mega stops the wheels by itself if no message arrives for 500 ms,
    so call drive() regularly (every 0.1 s), also with zeros.
    """

    def __init__(self, port=MEGA_PORT):
        import serial

        self.ser = serial.Serial(port, MEGA_BAUD, timeout=0)
        time.sleep(2)              # the Mega resets when the port opens
        self.rx = b""
        self.measured = [0.0, 0.0, 0.0, 0.0]

    def drive(self, vx, vy, wz):
        """Sends the wheel speeds for this robot velocity; returns the target rpm."""

        rpm = inverse_kinematics(vx, vy, wz)
        self.ser.write("{:.2f},{:.2f},{:.2f},{:.2f}\n".format(*rpm).encode())
        self.read_measured()
        return rpm

    def read_measured(self):
        """Newest "FL,FR,BL,BR" reply from the Mega (rpm), kept in self.measured."""

        self.rx += self.ser.read(self.ser.in_waiting or 1)
        lines = self.rx.split(b"\n")
        self.rx = lines[-1]

        for line in reversed(lines[:-1]):
            parts = line.decode(errors="ignore").strip().split(",")
            if len(parts) == 4:
                try:
                    self.measured = [float(p) for p in parts]
                    break
                except ValueError:
                    pass
        return self.measured

    def close(self):
        try:
            self.drive(0, 0, 0)
        finally:
            self.ser.close()


# ============================================================
# JUNCTIONS AND CORNERS: how each tape bends at its far end
# ============================================================

def faint_tape_mask(frame, mask=None):
    """Tape mask that also finds faint, thin, far tape (rows below JUNCTION_TOP only):
    blue_mask() OR blueness clearly above the floor around it. mask: blue_mask(frame), to reuse it."""

    if mask is None:
        mask = blue_mask(frame)

    floor = frame[JUNCTION_TOP:].astype(np.int16)
    blueness = (floor[..., 0] - (floor[..., 1] + floor[..., 2]) // 2).astype(np.float32)
    local = cv2.blur(blueness, (FAINT_BLUR, FAINT_BLUR))

    out = np.zeros_like(mask)
    out[JUNCTION_TOP:] = ((blueness - local) > FAINT_BLUENESS).astype(np.uint8) * 255
    out |= mask
    out[:JUNCTION_TOP] = 0
    return cv2.morphologyEx(out, cv2.MORPH_CLOSE, OPEN_KERNEL)


def piece_bend(ys, xs):
    """Pixels of one tape piece -> 'left' / 'right' / 'straight' (its far end), or None if too short."""

    top, bottom = ys.min(), ys.max()
    if bottom - top < 12:
        return None

    near = ys >= top + 0.5 * (bottom - top)              # nearer half: the tape's own direction
    if near.sum() < 10:
        return None
    a, b = np.polyfit(ys[near], xs[near], 1)             # x = a*y + b

    band = ys <= top + BEND_TOP_BAND
    xp = a * (top + BEND_TOP_BAND / 2.0) + b             # where the line would be at the far end
    past_left, past_right = xp - xs[band].min(), xs[band].max() - xp

    if past_left > BEND_PX and past_left > 2 * past_right:
        return "left"
    if past_right > BEND_PX and past_right > 2 * past_left:
        return "right"
    return "straight"


def piece_dots(crop, x0, y0):
    """Dots along one tape piece (for drawing): the middle of each short run
    across it, sampled every DOT_STEP rows (steep parts) and columns (flat parts)."""

    dots = []
    for axis in (0, 1):
        lines = (crop if axis == 0 else crop.T)[::DOT_STEP].astype(np.int8)
        edges = np.diff(np.pad(lines, ((0, 0), (1, 1)), "constant"), axis=1)
        starts, ends = np.argwhere(edges == 1), np.argwhere(edges == -1)   # one start and one end per run, in order
        short = (ends[:, 1] - starts[:, 1]) <= 30
        line_no = starts[short, 0] * DOT_STEP
        middle = (starts[short, 1] + ends[short, 1] - 1) // 2
        if axis == 0:
            dots += list(zip((x0 + middle).tolist(), (y0 + line_no).tolist()))
        else:
            dots += list(zip((x0 + line_no).tolist(), (y0 + middle).tolist()))
    return dots


def tape_pieces(frame, mask=None):
    """Tape pieces on the floor, nearest first. Each: dict with top_y/top_x (far
    end), bottom_y/bottom_x (near end), area, bend, dots."""

    tape = faint_tape_mask(frame, mask)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(tape)
    pieces = []

    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if area < JUNCTION_MIN_AREA:
            continue

        crop = labels[y:y + h, x:x + w] == i             # inside its bounding box only
        ys, xs = np.nonzero(crop)
        top, bottom = ys.min(), ys.max()
        pieces.append({
            "top_y": int(y + top), "top_x": int(x + xs[ys == top].mean()),
            "bottom_y": int(y + bottom), "bottom_x": int(x + xs[ys == bottom].mean()),
            "area": int(area),
            "left_x": int(x), "right_x": int(x + w - 1),
            "bend": piece_bend(ys + y, xs + x),
            "dots": piece_dots(crop, x, y),
        })

    return sorted(pieces, key=lambda p: -p["bottom_y"])


def find_junction(frame, mask=None):
    """One frame -> (kind, distance_cm, info). mask: blue_mask(frame), to reuse it.

    kind: "corner-left", "corner-right", "junction" (both lanes bend outward),
    "?" (lanes end early, or only one bends outward) or None.
    distance_cm: from the camera lens to the bend / end.
    info: {"left", "right", "pieces"} for drawing.
    """

    pieces = tape_pieces(frame, mask)

    # the two lanes: the pieces that come from the near part of the image,
    # the left one starting in the left half, the right one in the right half
    near = [p for p in pieces if p["bottom_y"] >= cm_to_row(JUNCTION_END_CM)]
    left = next((p for p in near if p["bottom_x"] < FRAME_W / 2), None)
    right = next((p for p in near if p["bottom_x"] >= FRAME_W / 2), None)
    info = {"left": left, "right": right, "pieces": pieces}

    lb = left["bend"] if left else None
    rb = right["bend"] if right else None
    far = lambda p: row_to_cm(p["top_y"])

    # a corner only when the lanes agree (or the other lane is out of view):
    # the left lane can only bend right at a right corner, and vice versa
    if lb == "right" and rb in ("right", None):
        return "corner-right", far(left), info
    if rb == "left" and lb in ("left", None):
        return "corner-left", far(right), info
    if lb == "left" and rb == "right":
        return "junction", max(far(left), far(right)), info

    # only one lane bending outward is NOT decided: an early view of a corner
    # (the other lane's bend still out of range) looks the same as a T that
    # opens to one side. It falls through to "?" (slow down only).

    outward = [p for p, bend, side in ((left, lb, "left"), (right, rb, "right")) if bend == side]
    ends = [far(p) for p in (left, right) if p is not None and far(p) is not None and far(p) <= JUNCTION_END_CM]
    ends += [far(p) for p in outward if far(p) is not None]
    if ends:
        return "?", max(ends), info

    return None, None, info


class JunctionDetector:
    """find_junction() on every frame; reports a kind only after
    JUNCTION_CONFIRM frames in a row agree on it."""

    def __init__(self):
        self.kind = None           # confirmed kind, or None
        self.distance_cm = None    # latest distance to it
        self.info = None
        self._candidate = None
        self._count = 0

    def update(self, frame, mask=None):
        kind, distance_cm, self.info = find_junction(frame, mask)

        if kind is not None and kind == self._candidate:
            self._count += 1
        else:
            self._candidate = kind
            self._count = 1 if kind is not None else 0

        if kind is not None and self._count >= JUNCTION_CONFIRM:
            self.kind, self.distance_cm = kind, distance_cm
        elif kind is None:
            self.kind = self.distance_cm = None

        return self.kind, self.distance_cm


BEND_ARROWS = {"left": "<", "right": ">", "straight": "|"}


def draw_junction(vis, detector):
    """Dots along every tape, each lane's bend at its far end, and the confirmed kind."""

    info = detector.info or {}
    for p in info.get("pieces", []):
        for x, y in p["dots"]:
            cv2.circle(vis, (x, y), 2, (0, 255, 255), -1)

    for side, colour in (("left", (255, 128, 0)), ("right", (0, 0, 255))):
        lane = info.get(side)
        if lane is not None and lane["bend"] is not None:
            cv2.putText(vis, BEND_ARROWS[lane["bend"]], (lane["top_x"] - 8, max(lane["top_y"] - 8, 15)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, 3)

    cv2.line(vis, (0, JUNCTION_TOP), (24, JUNCTION_TOP), (128, 128, 128), 1)

    if detector.kind is not None:
        name = detector.kind.upper() if detector.kind.startswith("corner") else "JUNCTION " + detector.kind
        cv2.putText(vis, "%s  %.0f cm" % (name, detector.distance_cm), (10, 125),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)

    return vis


# ============================================================
# T-JUNCTION TURN (agreed plan, see TURN_* settings)
# ============================================================

class TurnManoeuvre:
    """Creep into the junction, then turn to the chosen side, one control
    tick at a time, using odometry from the measured wheel speeds.

        turn = TurnManoeuvre("right")
        every 0.1 s:  vx, vy, wz = turn.step(mega.measured, dt, blocked, lanes_found)
        turn.state:   CREEP -> ROTATE <-> NUDGE -> DONE (or GAVE_UP)
    """

    CREEP_TIMEOUT = 8.0        # s, stop creeping if the encoders show no progress

    def __init__(self, side):
        self.side = side
        self.sign = -1.0 if side == "right" else 1.0     # wz > 0 rotates left
        self.state = "CREEP"
        self.travel_cm = 0.0       # forward distance in the current CREEP / NUDGE
        self.turned_deg = 0.0      # rotation towards the chosen side so far
        self.creep_time = 0.0
        self.next_nudge_deg = TURN_TARGET_DEG    # no nudge before the target angle

    def step(self, rpm, dt, blocked, lanes_found):
        vx, _, wz = forward_kinematics(rpm)
        self.travel_cm += vx * dt * 100
        self.turned_deg += self.sign * np.degrees(wz * dt)

        if self.state == "CREEP":
            self.creep_time += dt
            if self.travel_cm < TURN_CREEP_CM and self.creep_time < self.CREEP_TIMEOUT:
                return TURN_CREEP_VX, 0.0, 0.0          # allowed past the red box: it does not reach the tape
            self.state = "ROTATE"

        if self.state == "NUDGE":
            if not blocked and not lanes_found and self.travel_cm < TURN_NUDGE_CM:
                return TURN_CREEP_VX, 0.0, 0.0
            self.state = "ROTATE"

        if self.state == "ROTATE":
            if self.turned_deg >= TURN_MIN_DEG and lanes_found and not blocked:
                self.state = "DONE"
            elif self.turned_deg >= TURN_MAX_DEG:
                self.state = "GAVE_UP"
            elif self.turned_deg >= self.next_nudge_deg and not blocked:
                self.state = "NUDGE"                      # green but no lanes yet: move up a little
                self.travel_cm = 0.0
                self.next_nudge_deg = self.turned_deg + TURN_NUDGE_EVERY_DEG
                return TURN_CREEP_VX, 0.0, 0.0
            else:
                return 0.0, 0.0, self.sign * TURN_WZ      # rotate (always while the box is red)

        return 0.0, 0.0, 0.0                              # DONE / GAVE_UP: stand still

    def describe(self):
        return "TURN %s: %s  %.0f cm  %.0f deg" % (self.side.upper(), self.state, self.travel_cm, self.turned_deg)



# ============================================================
# STEP 5: STEERING (lane offset -> robot velocity)
# ============================================================

class Steering:
    """PD on the lane offset (see STEER_* settings). step() -> (vx, wz)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.prev_error = None
        self.d_error = 0.0
        self.steer = 0.0

    def step(self, offset_px, dt, vx_max=LANE_VX):
        error = float(np.clip(offset_px / (FRAME_W / 2.0), -1.0, 1.0))

        if self.prev_error is not None and dt > 0:
            d = (error - self.prev_error) / dt
            self.d_error = (1 - STEER_D_FILTER) * self.d_error + STEER_D_FILTER * d
        self.prev_error = error

        self.steer = float(np.clip(STEER_KP * error + STEER_KD * self.d_error, -1.0, 1.0))
        vx = vx_max * (1.0 - STEER_SLOWDOWN * abs(self.steer))
        wz = -MAX_WZ * self.steer
        return vx, wz



class LostRecovery:
    """Lanes lost in AUTO (e.g. a corner): forward until the box is red,
    rotate towards side until it is green, repeat until the lanes are found.

        rec = LostRecovery("right")
        every 0.1 s:  vx, vy, wz = rec.step(mega.measured, dt, blocked, lanes_found)
        rec.state:    FORWARD <-> ROTATE -> DONE (or GAVE_UP)
    """

    def __init__(self, side, vx=LANE_VX_JUNCTION):
        self.side = side
        self.vx = vx                                     # forward speed while searching
        self.sign = -1.0 if side == "right" else 1.0     # wz > 0 rotates left
        self.state = "FORWARD"
        self.forward_cm = 0.0      # forward since the box was last red
        self.turned_deg = 0.0
        self.reason = ""

    def step(self, rpm, dt, blocked, lanes_found):
        vx, _, wz = forward_kinematics(rpm)
        self.forward_cm += max(vx, 0.0) * dt * 100
        self.turned_deg += self.sign * np.degrees(wz * dt)

        if self.state in ("DONE", "GAVE_UP"):
            return 0.0, 0.0, 0.0

        if lanes_found:
            self.state = "DONE"
            return 0.0, 0.0, 0.0

        if self.state == "FORWARD":
            if blocked:
                self.state = "ROTATE"
                self.forward_cm = 0.0
            elif self.forward_cm > LOST_FORWARD_MAX_CM:
                self.state, self.reason = "GAVE_UP", "no tape ahead after %.0f cm" % self.forward_cm
                return 0.0, 0.0, 0.0
            else:
                return self.vx, 0.0, 0.0

        if self.state == "ROTATE":
            if abs(self.turned_deg) > LOST_MAX_DEG:
                self.state, self.reason = "GAVE_UP", "turned %.0f deg" % self.turned_deg
                return 0.0, 0.0, 0.0
            if not blocked:
                self.state = "FORWARD"
                return self.vx, 0.0, 0.0
            return 0.0, 0.0, self.sign * TURN_WZ

        return 0.0, 0.0, 0.0

    def describe(self):
        return "LOST, searching %s: %s  %.0f cm  %.0f deg" % (self.side.upper(), self.state, self.forward_cm,
                                                              self.turned_deg)
