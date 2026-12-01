# Step 4: Lane centre Xc and lane width W
#
#   Both lanes seen  : Xc = (Xl + Xr) / 2        W = Xr - Xl  (learned, smoothed)
#   Only left seen   : Xc = Xl + W / 2           W frozen
#   Only right seen  : Xc = Xr - W / 2           W frozen
#   Neither seen     : last Xc kept for LOST_HOLD s (HOLD), then LOST
#
# Start with the robot CENTRED in the lane and both lanes visible:
#   1. wait until W is learned (top-left shows W=...px instead of "learning")
#   2. press c: the current Xc becomes CENTRE_X, the robot's centre line
#      (purple). From then on "offset" = how far the lane centre is from
#      the robot centre, which is what Step 5 steers on.
#
# On screen: yellow triangle = Xc, purple line = robot centre (CENTRE_X),
# yellow arrow = offset, thin yellow bar = W around Xc, mode colour:
# BOTH green, LEFT blue, RIGHT red, HOLD orange, LOST dark red.
#
# Usage:
#   python step4_center_width.py --source 1
#   python step4_center_width.py --images "snapshots/snapshot_*.png"
#       (W is kept between images: show a centred image first)
#
# Keys (click the video window first):
#   c = calibrate CENTRE_X   w = re-learn W   r = reset lane memory
#   n = next image           s = save snapshot   p = print values   q = quit

import argparse
import glob

import cv2
import numpy as np

import lane_lib
from lane_lib import (FRAME_H, FRAME_W, FpsCounter, LaneCentre, LaneLabeller, draw_centre, draw_lanes,
                      find_tapes, lane_image, open_camera, read_frame, save_snapshot)

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--images", default=None, help='step through saved images, e.g. "snapshots/snapshot_*.png"')
args = parser.parse_args()

centre_x = lane_lib.CENTRE_X
ref_row = lane_lib.REF_ROW


def print_values():
    print("\n# ---- paste into lane_lib.py ----")
    print(f"CENTRE_X = {centre_x:.0f}")
    print(f"# learned lane width W = {'-' if centre.w is None else f'{centre.w:.0f}'} px on REF_ROW = {ref_row}\n")


# ---------------- Source ----------------

image_paths = sorted(glob.glob(args.images)) if args.images else []
image_index = 0
cap = None if image_paths else open_camera(args.source)

if args.images and not image_paths:
    raise SystemExit(f"No images match {args.images}")

labeller = LaneLabeller()
centre = LaneCentre()
fps_counter = FpsCounter()
last_image_index = -1

while True:

    if image_paths:
        frame = cv2.resize(cv2.imread(image_paths[image_index]), (FRAME_W, FRAME_H))

        if image_index != last_image_index:
            labeller.reset()          # each saved image is a separate moment
            last_image_index = image_index
    else:
        frame = read_frame(cap)

        if frame is None:
            print("End of video")
            break

    fps = fps_counter.tick()

    # ---------------- Steps 2, 3, 4 ----------------
    lanes = lane_image(frame)
    tapes = find_tapes(lanes, ref_row)
    left, right = labeller.update(tapes)
    centre.update(left, right)

    # ---------------- Display ----------------
    vis = draw_lanes(frame, tapes, left, right, labeller, ref_row)
    vis = draw_centre(vis, centre, ref_row, centre_x)

    title = image_paths[image_index].replace("\\", "/").split("/")[-1] if image_paths else f"FPS {fps:.1f}"
    cv2.putText(vis, title, (10, FRAME_H - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    lanes_vis = cv2.cvtColor(lanes, cv2.COLOR_GRAY2BGR)
    cv2.line(lanes_vis, (0, ref_row), (FRAME_W, ref_row), (0, 255, 255), 1)

    cv2.imshow("Step 4 - Centre and width | Lane image", np.hstack([vis, lanes_vis]))

    key = cv2.waitKey(30 if image_paths else 1) & 0xFF

    if key == ord('c'):
        if centre.mode == "BOTH" and centre.xc is not None:
            centre_x = centre.xc
            print(f"CENTRE_X set to {centre_x:.0f}")
        else:
            print("Calibrate with the robot centred and BOTH lanes seen")

    elif key == ord('w'):
        centre.reset_width()
        print("Re-learning W - keep both lanes in view")

    elif key == ord('r'):
        labeller.reset()
        print("Lane memory reset")

    elif key == ord('n') and image_paths:
        image_index = (image_index + 1) % len(image_paths)

    elif key == ord('s'):
        print("Saved", save_snapshot(frame, "snapshot"))
        print("Saved", save_snapshot(vis, "step4"))

    elif key == ord('p'):
        print_values()

    elif key == ord('q'):
        break

print_values()

if cap is not None:
    cap.release()
cv2.destroyAllWindows()
