# Step 2: Grayscale lane image - blue tape bright, floor dark
# Same idea as the heat shrink in Lab 4 (Task B3/B4): HSV threshold ->
# binary image where only the object is white. Here the object is the
# blue tape, and only the floor region in front of the robot is kept.
#
# Move the sliders until:
#   - both tapes are solid white along their whole visible length
#   - the floor, shadows and reflections are black
#   - the ROI line sits just above where the tape gets too small / blurry
#
# Usage:
#   python step2_gray_mask.py --source 1          (robot webcam on the PC)
#   python step2_gray_mask.py --image snapshots/snapshot_1.png
#
# Keys (click the video window first so it has focus):
#   s = save snapshot (camera + lane image)   p = print values   q = quit
#   The values are also printed when you quit.

import argparse

import cv2
import numpy as np

import lane_lib
from lane_lib import FpsCounter, lane_image, open_camera, read_frame, save_snapshot

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--image", default=None, help="tune on a saved image instead of the camera")
args = parser.parse_args()

# ---------------- Sliders ----------------

CONTROLS = "Step 2 - Sliders"
cv2.namedWindow(CONTROLS, cv2.WINDOW_NORMAL)
cv2.resizeWindow(CONTROLS, 500, 320)


def nothing(_):
    pass


cv2.createTrackbar("H min", CONTROLS, lane_lib.HSV_MIN[0], 179, nothing)
cv2.createTrackbar("H max", CONTROLS, lane_lib.HSV_MAX[0], 179, nothing)
cv2.createTrackbar("S min", CONTROLS, lane_lib.HSV_MIN[1], 255, nothing)
cv2.createTrackbar("S max", CONTROLS, lane_lib.HSV_MAX[1], 255, nothing)
cv2.createTrackbar("V min", CONTROLS, lane_lib.HSV_MIN[2], 255, nothing)
cv2.createTrackbar("V max", CONTROLS, lane_lib.HSV_MAX[2], 255, nothing)
cv2.createTrackbar("ROI top %", CONTROLS, int(lane_lib.ROI_TOP_FRAC * 100), 95, nothing)


def read_sliders():
    hsv_min = (cv2.getTrackbarPos("H min", CONTROLS),
               cv2.getTrackbarPos("S min", CONTROLS),
               cv2.getTrackbarPos("V min", CONTROLS))
    hsv_max = (cv2.getTrackbarPos("H max", CONTROLS),
               cv2.getTrackbarPos("S max", CONTROLS),
               cv2.getTrackbarPos("V max", CONTROLS))
    roi_top_frac = cv2.getTrackbarPos("ROI top %", CONTROLS) / 100.0

    return hsv_min, hsv_max, roi_top_frac


def print_values(hsv_min, hsv_max, roi_top_frac):
    print("\n# ---- paste into lane_lib.py ----")
    print(f"HSV_MIN = {hsv_min}")
    print(f"HSV_MAX = {hsv_max}")
    print(f"ROI_TOP_FRAC = {roi_top_frac:.2f}\n")


# ---------------- Source ----------------

still = None
cap = None

if args.image:
    still = cv2.resize(cv2.imread(args.image), (lane_lib.FRAME_W, lane_lib.FRAME_H))
else:
    cap = open_camera(args.source)

fps_counter = FpsCounter()

while True:

    frame = still.copy() if still is not None else read_frame(cap)

    if frame is None:
        print("End of video")
        break

    fps = fps_counter.tick()
    hsv_min, hsv_max, roi_top_frac = read_sliders()

    # tape bright, floor dark
    lanes = lane_image(frame, hsv_min, hsv_max, roi_top_frac)

    # ---------------- Display ----------------
    roi_y = int(lane_lib.FRAME_H * roi_top_frac)
    white_percent = 100.0 * np.count_nonzero(lanes) / lanes.size

    camera_vis = frame.copy()
    cv2.line(camera_vis, (0, roi_y), (lane_lib.FRAME_W, roi_y), (0, 255, 0), 2)
    cv2.putText(camera_vis, f"FPS {fps:.1f}   ROI below green line", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    lanes_vis = cv2.cvtColor(lanes, cv2.COLOR_GRAY2BGR)
    cv2.line(lanes_vis, (0, roi_y), (lane_lib.FRAME_W, roi_y), (0, 255, 0), 1)
    cv2.putText(lanes_vis, f"white = tape: {white_percent:.1f}% of image", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    cv2.imshow("Step 2 - Camera | Lane image", np.hstack([camera_vis, lanes_vis]))

    key = cv2.waitKey(30 if still is not None else 1) & 0xFF

    if key == ord('s'):
        print("Saved", save_snapshot(frame, "snapshot"))
        print("Saved", save_snapshot(lanes, "lanes"))

    elif key == ord('p'):
        print_values(hsv_min, hsv_max, roi_top_frac)

    elif key == ord('q'):
        break

print_values(*read_sliders())

if cap is not None:
    cap.release()
cv2.destroyAllWindows()
