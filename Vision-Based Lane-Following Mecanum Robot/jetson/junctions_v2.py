# Junction detection for v2: also T junctions approached from the SIDE.
#
# lane_lib.find_junction() (v1, unchanged) finds corners and junctions seen
# from the stem only when both lanes visibly bend outward. From the T videos
# (2026-10-22 18:53-18:56):
#   - from the stem: both lanes END at about the same distance; the outward
#     bends are often separate short pieces, not joined to the lanes
#   - along the top bar: one lane ends / bends away (the opening) while the
#     OTHER lane carries straight on past it
#   - an early corner looks like a side T, but its other lane bends too
#     (or is not seen carrying on), so a side T needs the other lane seen
#     straight at least SIDE_GO_ON_CM beyond the opening
# Decisions are made only within DECIDE_CM; further away it is "?".
#
#   kind, distance_cm, info = find_junction_v2(frame, mask)
#   kind: "corner-left" / "corner-right" / "junction" (from the stem: ask
#         Left/Right) / "T-left" / "T-right" (opening on that side: ask
#         Straight/Left or Straight/Right) / "?" / None

import math
from collections import Counter, deque

import cv2

from lane_lib import (FRAME_H, FRAME_W, JUNCTION_END_CM, JUNCTION_TOP, LANE_WIDTH_CM, LENS_TO_ROBOT_CENTRE,
                      TURN_WZ, cm_to_row, row_to_cm, tape_pieces)

DECIDE_CM = 123            # (110 before the 2 Nov formula: same image row) junction kinds are only decided this close (lens to the opening)
STEM_MATCH_CM = 45         # both lanes end within this of each other = seen from the stem
SIDE_GO_ON_CM = 50         # the other lane must carry on at least this much past the opening
TOP_CUT_PX = 4             # a tape reaching this close to JUNCTION_TOP carries on out of view


MIN_LANE_PIECE_CM = 15    # a piece shorter than this on the floor is not a lane (run 29 Oct 13:58:
                          # a blue scrap ~9 px tall, 24-30 cm ahead, was taken for the left lane
                          # "ending" -> false T-left; real lanes run from near the bottom of the view)


def piece_length_cm(p):
    """Floor length of a tape piece from its near to its far end (far end above
    the calibrated floor = long)."""

    near_cm, far_cm = row_to_cm(p["bottom_y"]), row_to_cm(p["top_y"])
    if near_cm is None:
        return 0.0
    return float("inf") if far_cm is None else far_cm - near_cm


INNER_STRAIGHT_CORNER = True
INNER_STUB_CM = 25        # ...and the stub ends at least this much nearer than the other lane's bend
EDGE_PX = 12              # a piece reaching this close to the bottom or a side of the image
SCRAP_CHECK_CM = 76       # (60 before the 2 Nov formula: same image row) only pieces starting closer than this are checked (further away the
                          # bar of a T is only a few cm deep: run 23 Oct 16:17 at a wall)


def is_lane_piece(p):
    """Close up, a lane comes in from the bottom or a side edge of the view, or is long;
    a short blob floating in the middle of the floor is a scrap. (Length alone was too
    strict: far away 15 cm is a few px, and the replay of 23 Oct dropped real junctions
    with it, so pieces further than SCRAP_CHECK_CM are not checked.)"""

    if MIN_LANE_PIECE_CM <= 0:
        return True
    near_cm = row_to_cm(p["bottom_y"])
    if near_cm is None or near_cm >= SCRAP_CHECK_CM:
        return True
    at_edge = (p["bottom_y"] >= FRAME_H - 1 - EDGE_PX or p["left_x"] <= EDGE_PX
               or p["right_x"] >= FRAME_W - 1 - EDGE_PX)     # also a bar across, run 22 Oct 19:12
    return at_edge or piece_length_cm(p) >= MIN_LANE_PIECE_CM


def find_junction_v2(frame, mask=None):
    pieces = tape_pieces(frame, mask)
    near = [p for p in pieces if p["bottom_y"] >= cm_to_row(JUNCTION_END_CM) and is_lane_piece(p)]
    left = next((p for p in near if p["bottom_x"] < FRAME_W / 2), None)
    right = next((p for p in near if p["bottom_x"] >= FRAME_W / 2), None)
    info = {"left": left, "right": right, "pieces": pieces}

    lb = left["bend"] if left else None
    rb = right["bend"] if right else None

    def far(p):
        return row_to_cm(p["top_y"]) if p is not None else None

    def cut(p):                                           # reaches the top of the searched area
        return p is not None and p["top_y"] <= JUNCTION_TOP + TOP_CUT_PX

    def bridged(p):
        # (4 Nov) the lane carries on after a short gap: a white floor line across it cut the blue
        # tape in two and made a "T-left" on a straight (notjunction_163, _165). Another piece that
        # starts within BRIDGE_GAP_CM beyond this one's end, in line with it, is the same lane.
        if not BRIDGE_GAPS or far(p) is None:
            return False
        gap_row = cm_to_row(far(p) + BRIDGE_GAP_CM)
        dy = p["top_y"] - p["bottom_y"]
        slope = (p["top_x"] - p["bottom_x"]) / float(dy) if dy else 0.0     # x change per row
        for q in pieces:
            if q is p or not (gap_row <= q["bottom_y"] <= p["top_y"] + 3) or q["top_y"] >= q["bottom_y"] - 5:
                continue
            x_expected = p["top_x"] + slope * (q["bottom_y"] - p["top_y"])
            if abs(q["bottom_x"] - x_expected) <= BRIDGE_X_PX:
                return True
        return False

    def ends(p):                                          # ends ahead, within reach
        return (p is not None and not cut(p) and far(p) is not None and far(p) <= JUNCTION_END_CM
                and not bridged(p))

    def goes_on_past(p, opening_cm):                      # straight on, well past the opening
        return (p is not None and p["bend"] == "straight"
                and (cut(p) or (far(p) is not None and far(p) >= opening_cm + SIDE_GO_ON_CM)))

    # 1. corners: the lanes agree (unchanged from v1); with INNER_STRAIGHT_CORNER also when
    # the inner lane is a straight stub - one lane bending INWARD is a corner (at a T or +
    # lanes end straight or bend outward). Run 30 Oct 17:48 at 36 s: left corner, left lane
    # a straight stub ending 60 cm ahead -> "both lanes end" -> junction question.
    # Only if the stub ends INNER_STUB_CM nearer than the bend: at a real junction both lanes
    # end about level (replay: 110 / 91 cm and 96 / 96 cm), at corners 30-52 cm apart.
    def stub(p, other):
        return (INNER_STRAIGHT_CORNER and p is not None and p["bend"] == "straight" and far(p) is not None
                and far(other) is not None and far(other) - far(p) >= INNER_STUB_CM)
    if lb == "right" and (rb in ("right", None) or stub(right, left)):
        return "corner-right", far(left), info
    if rb == "left" and (lb in ("left", None) or stub(left, right)):
        return "corner-left", far(right), info

    # 2. from the stem: both lanes end at about the same distance, none bends inward
    if ends(left) and ends(right) and abs(far(left) - far(right)) <= STEM_MATCH_CM:
        d = max(far(left), far(right))
        return ("junction" if d <= DECIDE_CM else "?"), d, info
    if lb == "left" and rb == "right":
        d = max(far(left), far(right))
        return ("junction" if d <= DECIDE_CM else "?"), d, info

    # 3. along the top bar: one side opens, the other lane carries straight on past it
    if left is not None and (ends(left) or lb == "left"):
        d = far(left)
        if d is not None and goes_on_past(right, d):
            return ("T-left" if d <= DECIDE_CM else "?"), d, info
    if right is not None and (ends(right) or rb == "right"):
        d = far(right)
        if d is not None and goes_on_past(left, d):
            return ("T-right" if d <= DECIDE_CM else "?"), d, info

    # 4. something ends or bends away, but not clear what
    seen = [far(p) for p in (left, right) if p is not None and (ends(p) or p["bend"] in ("left", "right"))]
    seen = [d for d in seen if d is not None]
    if seen:
        return "?", max(seen), info
    return None, None, info


HINT_CM = 140             # (5 Nov) both lanes ending nearer than this = something ahead: slow down


def junction_hint(raw_kind, info):
    """(5 Nov) Something junction-like is coming: this frame reads a junction / T, or BOTH lanes
    end within HINT_CM. Used to slow to corner speed BEFORE the vote is in: at 35 cm/s a + was
    read junction / ? / T-right in turn for ~1 s and never got its 3 votes (run 5 Nov 18:09, 44 s)."""
    if raw_kind in OPTIONS:
        return True
    ends = []
    for side in ("left", "right"):
        p = info.get(side) if info else None
        if p is None or p["top_y"] <= JUNCTION_TOP + TOP_CUT_PX:
            return False
        d = row_to_cm(p["top_y"])
        if d is None or d > HINT_CM:
            return False
        ends.append(d)
    return True


VOTE_WINDOW = 8           # last calls considered (~1 s: the live loop calls every 2nd frame)
BRIDGE_GAPS = True        # (4 Nov) a lane that carries on after a short gap does not "end" (False = off)
BRIDGE_GAP_CM = 15        # ...gap up to this long on the floor
BRIDGE_X_PX = 30          # ...and the next piece within this of where the lane would be
POOLED_MIN_CM = 60        # (4 Nov) pooled votes only for a junction at least this far
POOLED_VOTES = True       # (4 Nov) junction / T-left / T-right votes count together (False = off)
VOTE_NEED = 3             # a kind is reported once it has this many votes in the window
ONE_LANE_ENDS = 5         # "?" calls with one lane seen ending straight ahead that make a "junction"


def one_lane_ends(kind, info):
    """A "?" where only one lane is seen and it ends straight ahead: what a junction
    looks like when the other lane is out of view (the camera's view is narrow for
    these lanes). Run 17:00 on 2026-10-23: at a + the left lane vanished and only the
    right lane's end was seen (112 -> 56 cm); the "T-right" read later from the far
    side put the middle 50 cm too far, so it crossed the whole junction."""

    if kind != "?":
        return False
    seen = [p for p in (info["left"], info["right"]) if p is not None]
    if len(seen) != 1:
        return False
    p = seen[0]
    far = row_to_cm(p["top_y"])
    return (p["top_y"] > JUNCTION_TOP + TOP_CUT_PX and far is not None and far <= JUNCTION_END_CM
            and p["bend"] in ("straight", None))


class JunctionDetectorV2:
    """find_junction_v2() on every call; a kind is reported once it is the clear
    winner of the last VOTE_WINDOW calls with at least VOTE_NEED votes. "?" and
    nothing are neutral: near a junction one lane often drops out of view for a
    frame and the answer flickers to "?", which used to reset a "5 in a row" count
    (run 16:30 on 2026-10-23 missed a side T, a + and a T from the stem that way;
    voting catches all three, with no new triggers on that run's curves).
    ONE_LANE_ENDS calls in the window where one lane ends straight ahead, getting
    closer, also make a "junction" (see one_lane_ends; replayed on five runs it
    caught the + of run 17:00 and a stem T at a wall in run 16:17, and made no new
    plans elsewhere). Same interface as lane_lib.JunctionDetector."""

    def __init__(self):
        self.kind = None
        self.distance_cm = None
        self.info = None
        self._recent = deque(maxlen=VOTE_WINDOW)          # (kind, distance_cm, one lane ends)

    def update(self, frame, mask=None):
        kind, distance_cm, self.info = find_junction_v2(frame, mask)
        self.raw_kind = kind                              # this frame's reading, before the vote
        self._recent.append((kind, distance_cm, one_lane_ends(kind, self.info)))

        votes = Counter(k for k, _, _ in self._recent if k not in (None, "?"))
        ends = [(k, d) for k, d, e in self._recent if e]
        corners = votes["corner-left"] + votes["corner-right"]
        if len(ends) >= ONE_LANE_ENDS and corners <= 1 and ends[-1][1] <= ends[0][1] + 10:
            votes["junction"] += len(ends)
        self.kind = self.distance_cm = None
        if votes:
            best, count = votes.most_common(1)[0]
            if count >= VOTE_NEED and list(votes.values()).count(count) == 1:
                self.kind = best
                self.distance_cm = next((d for k, d, e in reversed(self._recent) if k == best or
                                         (best == "junction" and e)), None)              # latest reading
            elif POOLED_VOTES and corners <= 1:
                # (4 Nov) a + read as junction / T-right / T-left in turn never got 3 votes for one
                # kind and was not reported at all (run 4 Nov 17:51, 57 s). Together they count:
                # both sides open (or "junction" among them) = a junction, else that T.
                kinds = [k for k, _, _ in self._recent if k in OPTIONS]
                near = min((d for k, d, _ in self._recent if k in OPTIONS and d is not None), default=None)
                # only while still >= POOLED_MIN_CM away: replayed on all recordings, the pooled calls
                # nearer than that came mid-turn or at home clutter (37-59 cm), the real + at 84-94 cm
                if len(kinds) >= VOTE_NEED and near is not None and near >= POOLED_MIN_CM:
                    both = "junction" in kinds or ("T-left" in kinds and "T-right" in kinds)
                    self.kind = "junction" if both else Counter(kinds).most_common(1)[0][0]
                    self.distance_cm = min(d for k, d, _ in self._recent if k in OPTIONS and d is not None)

        return self.kind, self.distance_cm


# ============================================================
# WHAT TO DO AT A JUNCTION (agreed 2026-10-22)
# Seen ~1 m ahead -> ask (without stopping) -> drive until the robot's centre
# is in the middle of the junction (encoders) -> Straight: carry on;
# Left / Right: rotate 90 deg (encoders) -> resume lane following.
# Not answered by the middle -> stop and wait. At a T from the stem the red
# box stops it ~22 cm short of the middle: it creeps the rest (it does not
# reach the far tape).
# ============================================================

OPTIONS = {"junction": ["Left", "Straight", "Right"], "T-left": ["Straight", "Left"], "T-right": ["Straight", "Right"]}
CREEP_MAX_CM = 35.0        # most it creeps on past a red box to reach the middle (3 Nov: 30 -> 35, the box
                           # now goes red at 42 cm: a T middle is then ~31 cm on)
TURN_POINT_SHIFT_CM = -10      # (4 Nov) where it turns, moved this much (- = earlier). User at uni: "turning
                               # 10 cm too late" after the 2 Nov floor formula. 0 = no shift.
REFRESH_MIN_CM = 85          # (4 Nov) junction readings nearer than this are not used (odometry only)
REFRESH_MAX_JUMP_CM = 25   # a closer reading may move the middle this much; a bigger jump is
                           # another tape (run 18:30 on 2026-10-23: the opening's far edge moved
                           # it 50 cm on and the robot drove past a left turn)
CREEP_VX = 0.06            # m/s while creeping to the middle
TURN_DEG = 90.0
ARC_TURN = True            # (4 Nov) Left / Right as a rounded turn (ARC) instead of a pivot (TURN); False = pivot
ARC_RADIUS_CM = 25.0       # circle radius: < half the lane width (29 cm), so it stays inside the crossing
ARC_VX = 0.15              # m/s along the arc (at most the speed it was driving)
ARC_GAIN = 1.0             # odometry correction: off the circle by 10 % of R = turn 10 % tighter / wider
MAX_ARC_WZ = 0.8           # rad/s
ARC_TAPER_DEG = 20.0       # turn rate eased off over the last this many degrees
AFTER_TURN_IGNORE_CM = 60  # no new junction plans for this much driving after a turn
BAR_MIN_SPAN_CM = 25       # the crossing bar of a T spans at least this much sideways on the floor,
BAR_MAX_CM = 153           # (140 before the 2 Nov formula: same image row)   is at most this far from the robot's centre,
BAR_MAX_FIT_CM = 4.0       #   is straight (line-fit error),
BAR_CROSS_CM = 5           #   and crosses the robot's forward line (both sides by this much)
BAR_MAX_YAW_DEG = 60       # a piece running more forward than sideways is a lane, not a bar
BAR_JOIN_CM = 5.0          # pieces within this of one line are the same bar (gaps in the tape)
BAR_MAX_GAP_CM = 30        # a wider gap along the "bar" = the straight-on arm of a + junction
BAR_SMOOTH = 0.3           # how fast the junction direction follows new bar measurements
ALIGN_FAR_CM = 50          # tape across the box with the middle further than this = misaligned
ALIGN_TOL_DEG = 8          # line up with the junction direction to within this before going on
STEM_T_MAX_YAW_DEG = 20    # a bar this square across = a T seen from the stem: no Straight (a +
                           # never showed one: its arms' edges have a ~58 cm gap, 29 Oct replay)


def find_bar(info, w_px=None):
    """The crossing bar of a T seen from the stem, if in view.

    Returns (yaw_rad, distance_cm) or None:
      yaw: how far the robot points away from the stem direction (+ = turned left of it)
      distance: from the robot's centre to the bar, along the stem direction
    The bar is a long straight tape that crosses the robot's forward line; it
    may be broken into pieces lying on one line (run 19:46). The side stubs at
    a junction's near edge, and a + junction, have no such tape."""

    import numpy as np
    from centre_path import pixel_to_robot

    def fit(xs, ys):
        a, b = np.polyfit(ys, xs, 1)                       # x = a*y + b (runs sideways)
        return a, b, float(np.sqrt(np.mean((xs - (a * ys + b)) ** 2)))

    candidates = []                                        # sideways, straight pieces
    for piece in (info or {}).get("pieces", []):
        pts = [pixel_to_robot(x, y, w_px) for x, y in piece["dots"]]
        pts = [q for q in pts if q is not None and q[0] < BAR_MAX_CM]
        if len(pts) < 6:
            continue
        xs = np.array([q[0] for q in pts])
        ys = np.array([q[1] for q in pts])
        a, b, err = fit(xs, ys)
        if err <= BAR_MAX_FIT_CM and abs(math.degrees(math.atan(a))) <= BAR_MAX_YAW_DEG:
            candidates.append((ys.max() - ys.min(), xs, ys, a, b))
    if not candidates:
        return None

    # the widest piece, plus every other piece that lies on its line
    candidates.sort(key=lambda c: -c[0])
    _, xs, ys, a, b = candidates[0]
    for _, xs2, ys2, _, _ in candidates[1:]:
        if np.mean(np.abs(xs2 - (a * ys2 + b))) <= BAR_JOIN_CM:
            xs, ys = np.concatenate([xs, xs2]), np.concatenate([ys, ys2])
    a, b, err = fit(xs, ys)

    # a + junction's left and right arms start on one line too, but with the whole
    # straight-on arm (~58 cm) open between them; a real bar's breaks are a few cm
    # (run 18:35 on 2026-10-23: + "bar" gaps 54-70 cm, T bars 1-2 cm; the + was
    # taken for a T and the robot turned ~58 cm early)
    if len(ys) > 1 and float(np.max(np.diff(np.sort(ys)))) > BAR_MAX_GAP_CM:
        return None

    if (err > BAR_MAX_FIT_CM or ys.max() - ys.min() < BAR_MIN_SPAN_CM
            or ys.min() > -BAR_CROSS_CM or ys.max() < BAR_CROSS_CM):
        return None
    yaw = math.atan(a)                                     # bar normal = stem direction, at -yaw in the robot frame
    return yaw, b * math.cos(yaw)


class JunctionPlan:
    """A junction ahead, fixed in the world frame (odometry), and the turn there.

    The approach and the turn use the heading the robot had when it first saw
    the junction (ref_th): it drives straight to the middle (not along a path
    that may already curve into one arm) and turns to ref_th +- 90 deg, so a
    drift on the way in does not change where it ends up (run 19:12: junctions
    3, 4, 6 drifted 18-38 deg before turning).

        plan = JunctionPlan(kind, distance_cm, odo)
        plan.refresh(distance_cm, odo)     while it is still seen (closer = more accurate)
        plan.choose("Right")
        vx, vy, wz = plan.step(odo, dt, blocked, vx_max)   every control tick
        plan.state: APPROACH / WAIT (no answer yet) / TO_MIDDLE -> CREEP -> TURN -> DONE
                    or STRAIGHT -> DONE (40 cm past the middle)
    """

    def __init__(self, kind, distance_cm, odo, width_cm=LANE_WIDTH_CM):
        self.width_cm = width_cm                            # measured lane width (2 Nov; was always 58)
        self.kind = kind
        self.options = OPTIONS[kind]
        self.choice = None
        self.state = "APPROACH"
        self.ref_th = odo.th                                # heading along the lane, when first seen
        self.refresh(distance_cm, odo)
        self.creep_cm = 0.0

    def refresh(self, distance_cm, odo):
        """Middle of the junction = the opening's near edge + half a lane width, straight ahead.
        Only while the robot still points along ref_th (else the camera's "ahead" is elsewhere)."""
        if abs(math.degrees(_wrap(odo.th - self.ref_th))) > 10 and hasattr(self, "mx"):
            return
        # (4 Nov) only readings from REFRESH_MIN_CM on are used, averaged; nearer ones are ignored and
        # the middle comes closer by odometry alone. User, uni T: "at 110 cm it is accurate, as I move
        # ahead the distance changes randomly" - run 4 Nov 17:11 the camera distance fell 1.3x faster
        # than the robot drove (the lane's end slides along the opening's edge tape), and the robot
        # stopped ~15 cm from the middle with a last reading of 37 cm. Off: REFRESH_MIN_CM = 0.
        if hasattr(self, "mx") and distance_cm < REFRESH_MIN_CM:
            return
        ahead = distance_cm + self.width_cm / 2.0 + LENS_TO_ROBOT_CENTRE + TURN_POINT_SHIFT_CM   # from the robot's centre
        if hasattr(self, "mx") and abs(ahead - self.to_middle_cm(odo)) > REFRESH_MAX_JUMP_CM:
            return              # another tape (e.g. the opening's far edge), not the same junction
        mx = odo.x + ahead * math.cos(self.ref_th)
        my = odo.y + ahead * math.sin(self.ref_th)
        if distance_cm < REFRESH_MIN_CM:          # first seen already close: use it, nothing better
            self.mx, self.my = mx, my
            return
        self.far_readings = getattr(self, "far_readings", []) + [(mx, my)]
        self.mx = sum(p[0] for p in self.far_readings) / len(self.far_readings)
        self.my = sum(p[1] for p in self.far_readings) / len(self.far_readings)

    def see_bar(self, yaw, distance_cm, odo):
        """A T's crossing bar is in view: the junction direction is at right angles to
        it (whatever way the robot arrived), and the middle is half a lane before it.
        Square across = a T from the stem: only Left / Right (run 29 Oct 15:31 offered
        Straight at two of them; the bar shows ~2 s after the question)."""
        if abs(math.degrees(yaw)) <= STEM_T_MAX_YAW_DEG and self.options != ["Left", "Right"]:
            self.options = ["Left", "Right"]
            if self.choice == "Straight":
                self.choice = None                          # ask again
                if self.state == "STRAIGHT":
                    self.state = "APPROACH"
        if self.state not in ("APPROACH", "WAIT", "TO_MIDDLE"):
            return
        stem_th = odo.th - yaw
        if getattr(self, "bar_seen", False):
            stem_th = self.ref_th + BAR_SMOOTH * _wrap(stem_th - self.ref_th)
        self.ref_th = stem_th
        to_middle = distance_cm - self.width_cm / 2.0 + TURN_POINT_SHIFT_CM
        self.mx = odo.x + to_middle * math.cos(self.ref_th)
        self.my = odo.y + to_middle * math.sin(self.ref_th)
        self.bar_seen = True

    def see_more_openings(self, kind):
        """(4 Nov) A T-left / T-right plan that later sees "junction" or the other T before
        turning is a + after all: offer Left / Straight / Right (run 4 Nov 17:51, 92-98 s: a +
        planned as T-right never offered Left). The answer given so far stays."""
        if (self.kind in ("T-left", "T-right") and kind in ("junction", "T-left", "T-right") and kind != self.kind
                and self.state in ("APPROACH", "WAIT", "TO_MIDDLE")):
            self.kind = "junction"
            self.options = OPTIONS["junction"]
            return True
        return False

    def become_stem_t(self):
        """A side-opening plan that turns out to be a T seen from the stem: both lanes
        are gone and a crossing bar is ahead (run 16:11 on 2026-10-23: the left lane was
        hidden by another robot when the junction was judged "T-left", and the bar was
        never used, so it turned ~40 cm early). A Left / Right answer stays valid."""
        self.kind = "junction"
        self.options = OPTIONS["junction"]

    def to_middle_cm(self, odo):
        """Distance still to go along the junction's direction (negative = past the middle)."""
        return (self.mx - odo.x) * math.cos(self.ref_th) + (self.my - odo.y) * math.sin(self.ref_th)

    def choose(self, choice):
        if self.choice is None and choice in self.options:
            self.choice = choice

    def _steer_along(self, odo, vx, beyond_cm=0.0):
        """Pure pursuit to a point on the junction's line (through the middle, along
        ref_th): the middle itself, or further on - always at least 40 cm ahead."""
        from centre_path import pursuit_wz
        u = max(beyond_cm, 40.0 - self.to_middle_cm(odo))  # how far past the middle
        px = self.mx + u * math.cos(self.ref_th)
        py = self.my + u * math.sin(self.ref_th)
        return pursuit_wz(odo.to_robot(px, py), vx)

    def step(self, odo, dt, blocked, vx_max):
        """blocked: tape ACROSS the guard box (not a lane at its side)."""

        if self.state in ("APPROACH", "WAIT", "TO_MIDDLE"):
            if self.choice == "Straight" and self.kind in ("T-left", "T-right"):
                self.state = "DONE"                         # the other lane carries on: just keep following
                return 0.0, 0.0, 0.0
            if self.choice == "Straight":
                self.state = "STRAIGHT"                     # through a junction: hold the direction
            else:
                left_cm = self.to_middle_cm(odo)
                off_deg = math.degrees(_wrap(self.ref_th - odo.th))
                if blocked and left_cm > ALIGN_FAR_CM and abs(off_deg) > ALIGN_TOL_DEG:
                    # tape across, still far from the middle: the robot is crooked - line up first
                    return 0.0, 0.0, math.copysign(TURN_WZ, off_deg)
                if ARC_TURN and self.choice in ("Left", "Right") and left_cm <= ARC_RADIUS_CM:
                    self._start_arc(odo)
                elif blocked or left_cm <= 0:
                    if self.choice is None:
                        self.state = "WAIT"                 # at the junction, no answer: wait
                        return 0.0, 0.0, 0.0
                    self.state = "CREEP" if (blocked and left_cm > 0) else "TURN"
                else:
                    self.state = "TO_MIDDLE" if self.choice else "APPROACH"
                    return vx_max, 0.0, self._steer_along(odo, vx_max)

        if self.state == "STRAIGHT":
            if self.to_middle_cm(odo) < -40:
                self.state = "DONE"                         # well past the junction: back to lane following
                return 0.0, 0.0, 0.0
            if blocked:                                     # tape across: straight on is not possible here
                self.choice = None
                self.options = ["Left", "Right"]
                self.state = "WAIT"
                return 0.0, 0.0, 0.0
            return vx_max, 0.0, self._steer_along(odo, vx_max, beyond_cm=60.0)

        if self.state == "CREEP":
            if ARC_TURN and self.to_middle_cm(odo) <= ARC_RADIUS_CM:
                self._start_arc(odo)
            elif self.to_middle_cm(odo) <= 0 or self.creep_cm >= CREEP_MAX_CM:
                self.state = "TURN"
            else:
                # past the red box (it stays short of the far tape), along the junction's
                # direction even if the robot is crooked: mecanum, so sideways too
                a = _wrap(self.ref_th - odo.th)
                return CREEP_VX * math.cos(a), CREEP_VX * math.sin(a), 0.0

        if self.state == "ARC":
            # (4 Nov) a rounded 90 deg turn instead of a pivot: drive a circle of ARC_RADIUS_CM that
            # starts ARC_RADIUS_CM before the middle and ends ARC_RADIUS_CM into the new arm, on its
            # centre line. Odometry keeps it on the circle (too far out = turn tighter).
            goal = self.ref_th + math.radians(TURN_DEG if self.choice == "Left" else -TURN_DEG)
            left_deg = math.degrees(_wrap(goal - odo.th))
            if abs(left_deg) < 3.0 or left_deg * self.arc_sign < 0:
                self.state = "DONE"
                return 0.0, 0.0, 0.0
            vx = min(vx_max, ARC_VX)
            d = math.hypot(odo.x - self.arc_cx, odo.y - self.arc_cy)
            curv = (1.0 + ARC_GAIN * (d - ARC_RADIUS_CM) / ARC_RADIUS_CM) / ARC_RADIUS_CM     # 1/cm
            wz = min(vx * 100.0 * curv, MAX_ARC_WZ)
            if abs(left_deg) < ARC_TAPER_DEG:
                # (4 Nov) ease off over the last degrees: run 4 Nov 18:29 stopped at 93-100 deg
                wz *= max(abs(left_deg) / ARC_TAPER_DEG, 0.3)
            return vx, 0.0, self.arc_sign * wz

        if self.state == "TURN":
            goal = self.ref_th + math.radians(TURN_DEG if self.choice == "Left" else -TURN_DEG)
            left_deg = math.degrees(_wrap(goal - odo.th))
            if abs(left_deg) < 2.0:
                self.state = "DONE"
                return 0.0, 0.0, 0.0
            return 0.0, 0.0, math.copysign(TURN_WZ, left_deg)

        return 0.0, 0.0, 0.0

    def _start_arc(self, odo):
        self.state = "ARC"
        self.arc_sign = 1.0 if self.choice == "Left" else -1.0             # wz > 0 turns left
        side = self.ref_th + self.arc_sign * math.pi / 2                     # towards the new arm
        self.arc_cx = odo.x + ARC_RADIUS_CM * math.cos(side)
        self.arc_cy = odo.y + ARC_RADIUS_CM * math.sin(side)

    def note_creep(self, moved_cm):
        """moved_cm: forward distance this tick (only used while creeping)."""
        if self.state == "CREEP":
            self.creep_cm += abs(moved_cm)

    def describe(self, odo):
        return "JUNCTION %s: %s%s, middle in %.0f cm" % (self.kind, self.state,
                                                        " (" + self.choice + ")" if self.choice else "",
                                                        self.to_middle_cm(odo))


def _wrap(angle):
    """Angle in radians -> -pi..pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def draw_plan(vis, plan, odo):
    """Big route arrow at the top right during a junction: the chosen way
    (Left / Straight / Right) or "?" before an answer, and the distance to the middle."""

    if plan is None:
        return vis
    w = vis.shape[1]
    cx, cy, arm = w - 75, 175, 42
    colour = (0, 255, 255)
    cv2.rectangle(vis, (cx - 70, cy - 70), (cx + 70, cy + 85), (40, 40, 40), -1)

    if plan.choice is None:
        cv2.putText(vis, "?", (cx - 20, cy + 22), cv2.FONT_HERSHEY_SIMPLEX, 2.2, (0, 165, 255), 6)
        label = "which way?"
    else:
        tip = {"Left": (cx - arm, cy), "Right": (cx + arm, cy), "Straight": (cx, cy - arm)}[plan.choice]
        cv2.line(vis, (cx, cy + arm), (cx, cy), colour, 7)              # the way in, from below
        cv2.arrowedLine(vis, (cx, cy), tip, colour, 7, tipLength=0.45)  # the way out
        label = plan.choice
    cv2.putText(vis, label, (cx - 62, cy + 62), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
    cv2.putText(vis, "%.0f cm" % max(plan.to_middle_cm(odo), 0), (cx - 62, cy + 80),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return vis


GUARD_LANE_SLOPE = 0.35    # tape in the guard box steeper than this (rows per column) is a lane, not a bar


def box_tape(lanes):
    """What the tape in the guard box is: None (no tape), "across" (a flat tape -
    a T's bar), or "left" / "right" (a lane, diagonal, nearest on that side).
    v2.3: a diagonal lane spanning the box counted as "across" (run 19:59, 176 s)."""

    import numpy as np
    from lane_lib import GUARD_LEFT, GUARD_RIGHT, GUARD_TOP, tape_side

    box = lanes[GUARD_TOP:, GUARD_LEFT:GUARD_RIGHT] > 0
    cols = np.flatnonzero(box.any(axis=0))
    if len(cols) == 0:
        return None
    side = tape_side(lanes)
    if side is not None or len(cols) < 10:
        return side or "across"
    rows = np.array([np.flatnonzero(box[:, c]).mean() for c in cols])
    slope, _ = np.polyfit(cols, rows, 1)
    if abs(slope) < GUARD_LANE_SLOPE:
        return "across"
    nearest = cols[int(np.argmax(rows))]                   # where the tape comes closest to the robot
    return "left" if nearest < box.shape[1] / 2 else "right"
