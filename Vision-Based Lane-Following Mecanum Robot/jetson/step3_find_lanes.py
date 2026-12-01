# Step 3: Find Xl and Xr, and decide which tape is LEFT and which is RIGHT
#
#   camera -> lane image (Step 2) -> white blobs = pieces of tape
#          -> for each tape: x where it crosses REF_ROW, its lean, its angle
#          -> LEFT / RIGHT label (memory of where the lanes were last seen)
#
# On screen (left panel):
#   yellow line    REF_ROW, the row where Xl and Xr are measured
#   blue  = L      left lane      red = R   right lane
#   grey  = CROSS  tape running across the image (corner ahead), not a lane
#   filled dot     x measured on REF_ROW
#   ring           x extended from the tape's fitted line (tape left the image)
#   thin big ring  remembered position of a lane that is not seen
#
# Usage:
#   python step3_find_lanes.py --source 1                    (robot webcam)
#   python step3_find_lanes.py --images "snapshots/snapshot_*.png"
#
# Keys (click the video window first):
#   n = next image (image mode)   r = reset lane memory
#   s = save snapshot (raw frame + labelled view)
#   p = print values               q = quit

import argparse
import glob

import cv2
import numpy as np

import lane_lib
from lane_lib import (FRAME_H, FRAME_W, FpsCounter, LaneLabeller, draw_lanes, find_tapes,
                      lane_image, open_camera, read_frame, save_snapshot)

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--images", default=None, help='step through saved images, e.g. "snapshots/snapshot_*.png"')
args = parser.parse_args()

# ---------------- Sliders ----------------

CONTROLS = "Step 3 - Sliders"
cv2.namedWindow(CONTROLS, cv2.WINDOW_NORMAL)
cv2.resizeWindow(CONTROLS, 500, 120)


def nothing(_):
    pass


cv2.createTrackbar("REF_ROW", CONTROLS, lane_lib.REF_ROW, FRAME_H - 1, nothing)
cv2.createTrackbar("Min lane angle", CONTROLS, lane_lib.MIN_LANE_ANGLE, 45, nothing)


def print_values():
    print("\n# ---- paste into lane_lib.py ----")
    print(f"REF_ROW = {cv2.getTrackbarPos('REF_ROW', CONTROLS)}")
    print(f"MIN_LANE_ANGLE = {cv2.getTrackbarPos('Min lane angle', CONTROLS)}\n")


# ---------------- Source ----------------

image_paths = sorted(glob.glob(args.images)) if args.images else []
image_index = 0
cap = None if image_paths else open_camera(args.source)

if args.images and not image_paths:
    raise SystemExit(f"No images match {args.images}")

labeller = LaneLabeller()
fps_counter = FpsCounter()
last_image_index = -1

while True:

    if image_paths:
        frame = cv2.resize(cv2.imread(image_paths[image_index]), (FRAME_W, FRAME_H))

        # saved images are not one continuous drive, so each one starts
        # without memory (labels then come from the lean of the tape)
        if image_index != last_image_index:
            labeller.reset()
            last_image_index = image_index
    else:
        frame = read_frame(cap)

        if frame is None:
            print("End of video")
            break

    fps = fps_counter.tick()

    ref_row = max(cv2.getTrackbarPos("REF_ROW", CONTROLS), int(FRAME_H * lane_lib.ROI_TOP_FRAC))
    lane_lib.MIN_LANE_ANGLE = cv2.getTrackbarPos("Min lane angle", CONTROLS)

    # ---------------- Steps 2 and 3 ----------------
    lanes = lane_image(frame)
    tapes = find_tapes(lanes, ref_row)
    left, right = labeller.update(tapes)

    # ---------------- Display ----------------
    camera_vis = draw_lanes(frame, tapes, left, right, labeller, ref_row)

    title = image_paths[image_index].replace("\\", "/").split("/")[-1] if image_paths else f"FPS {fps:.1f}"
    cv2.putText(camera_vis, title, (10, FRAME_H - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    lanes_vis = cv2.cvtColor(lanes, cv2.COLOR_GRAY2BGR)
    cv2.line(lanes_vis, (0, ref_row), (FRAME_W, ref_row), (0, 255, 255), 1)

    cv2.imshow("Step 3 - Lanes | Lane image", np.hstack([camera_vis, lanes_vis]))

    key = cv2.waitKey(30 if image_paths else 1) & 0xFF

    if key == ord('n') and image_paths:
        image_index = (image_index + 1) % len(image_paths)

    elif key == ord('r'):
        labeller.reset()
        print("Lane memory reset")

    elif key == ord('s'):
        print("Saved", save_snapshot(frame, "snapshot"))      # raw, for re-testing
        print("Saved", save_snapshot(camera_vis, "step3"))    # with the labels drawn

    elif key == ord('p'):
        print_values()

    elif key == ord('q'):
        break

print_values()

if cap is not None:
    cap.release()
cv2.destroyAllWindows()
