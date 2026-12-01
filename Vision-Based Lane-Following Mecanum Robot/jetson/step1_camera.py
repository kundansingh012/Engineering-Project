# Step 1: Camera
# Open the webcam (or a recorded video), show every frame with the FPS,
# and save a snapshot with the 's' key. Snapshots of the taped floor are
# used in Step 2 to tune the blue threshold.
#
# Recording: 'r' starts / stops a video of the raw frames (no overlay) in
# Step_0/recordings/. A recording of the real track can be replayed later
# in steps 2-4 with --source recordings/<file>.avi, away from the track.
#
# Phone view: --stream serves the live view on http://<nano-ip>:5000 with
# Record and Snapshot buttons, so the monitor can be unplugged.
#
# Usage:
#   python3 step1_camera.py                     (robot webcam 0)
#   python3 step1_camera.py --source 1          (another camera)
#   python3 step1_camera.py --source clip.avi   (recorded video)
#   python3 step1_camera.py --record            (start recording at once)
#   python3 step1_camera.py --stream --no-window   (no monitor: use the phone page)
#
# Keys (click the video window first so it has focus):
#   s = save snapshot to Step_0/snapshots   r = start / stop recording   q = quit

import argparse
import signal

import cv2

from lane_lib import (FRAME_H, FRAME_W, RECORD_FPS, FpsCounter, open_camera, read_frame, save_snapshot,
                      start_recording, stop_recording)

# stream.sh starts this in the background, where Ctrl+C (SIGINT) is ignored;
# turn it back on so "./stream.sh stop" can close a recording properly
signal.signal(signal.SIGINT, signal.default_int_handler)

parser = argparse.ArgumentParser()
parser.add_argument("--source", default="0", help="camera index or video file")
parser.add_argument("--record", action="store_true", help="start recording at once")
parser.add_argument("--stream", action="store_true", help="live view + buttons on http://<nano-ip>:5000")
parser.add_argument("--no-window", action="store_true", help="no video window (no monitor / SSH); stop with Ctrl+C")
args = parser.parse_args()


# ============================================================
# MAIN LOOP
# ============================================================

if __name__ == "__main__":

    cap = open_camera(args.source)
    fps_counter = FpsCounter()

    server = None
    if args.stream:
        from stream_view import StreamView
        server = StreamView(["Record", "Snapshot"], title="Step 1 - Camera")
        server.start()

    writer, record_path, record_frames = None, None, 0
    if args.record:
        writer, record_path = start_recording()

    def toggle_recording():
        global writer, record_path, record_frames
        if writer is None:
            writer, record_path = start_recording()
            record_frames = 0
            message = "Recording " + record_path.name
        else:
            stop_recording(writer, record_path, record_frames)
            message = "Saved {} ({:.0f} s)".format(record_path.name, record_frames / RECORD_FPS)
            writer = None
        if server:
            server.status["message"] = message

    if args.no_window:
        print(f"Camera open, {FRAME_W} x {FRAME_H}, no window. Ctrl+C to stop.")
    else:
        print(f"Camera open, frames resized to {FRAME_W} x {FRAME_H}. s = snapshot, r = record, q = quit.")

    frame_count = 0
    try:
        while True:

            frame = read_frame(cap)

            if frame is None:
                print("End of video")
                break

            fps = fps_counter.tick()
            frame_count += 1

            # Buttons pressed on the phone
            if server:
                for name in server.pressed():
                    if name == "Record":
                        toggle_recording()
                    elif name == "Snapshot":
                        path = save_snapshot(frame)
                        print("Saved", path)
                        server.status["message"] = "Saved " + path.name

            if writer is not None:
                writer.write(frame)
                record_frames += 1

            if server:
                server.status.update(recording=writer is not None, fps=round(fps, 1),
                                     seconds=int(record_frames / RECORD_FPS) if writer else 0)

            if args.no_window and not server:
                if frame_count % 150 == 1:
                    print(f"  {record_frames} frames recorded, FPS {fps:.1f}")
                continue

            view = frame.copy()
            cv2.putText(view, f"FPS {fps:.1f}  {FRAME_W}x{FRAME_H}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            if writer is not None:
                cv2.circle(view, (FRAME_W - 30, 25), 10, (0, 0, 255), -1)
                cv2.putText(view, f"REC {record_frames / RECORD_FPS:.0f} s", (FRAME_W - 150, 32),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            if server:
                server.set_frame(view)

            if args.no_window:
                continue

            cv2.imshow("Step 1 - Camera", view)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('s'):
                print("Saved", save_snapshot(frame))

            elif key == ord('r'):
                toggle_recording()

            elif key == ord('q'):
                break

    except KeyboardInterrupt:
        pass

    finally:
        if writer is not None:
            stop_recording(writer, record_path, record_frames)
        cap.release()
        cv2.destroyAllWindows()
