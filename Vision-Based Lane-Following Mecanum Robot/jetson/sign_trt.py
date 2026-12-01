# Step 7: road signs with the YOLO model, on the Nano's GPU (TensorRT).
#
# ultralytics does not run on the Nano (Python 3.6), so the model goes
# best.pt -> best.onnx (laptop, imgsz 320, opset 12) -> best_fp16.engine (here):
#   /usr/src/tensorrt/bin/trtexec --onnx=best.onnx --saveEngine=best_fp16.engine --fp16
# This file only needs tensorrt + pycuda + OpenCV + numpy.
#
#   python3 sign_trt.py                       camera, prints signs + ms per frame
#   python3 sign_trt.py --source recordings/lanes_....avi --save   video, saves frames with boxes
#   python3 sign_trt.py --source snapshots/x.png --save            one picture
#
# In the live page (display only - no decisions are made from the signs):
#   signs = SignThread()                     runs in the background, ~5 times a second
#   signs.submit(frame); draw_signs(vis, signs.latest())

import argparse
import os
import threading
import time

import cv2
import numpy as np
import pycuda.driver as cuda
import tensorrt as trt

ENGINE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "best_fp16.engine")
NAMES = ["stop", "start", "left_straight", "right_straight", "two_way", "three_way"]   # from best.onnx
SIZE = 320                 # the model's input (export imgsz)
CONF = 0.5                 # lowest score that counts as a sign
NMS_IOU = 0.45             # boxes overlapping more than this are the same sign


class SignDetector:
    def __init__(self, engine_path=ENGINE):
        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        self.context = self.engine.create_execution_context()
        self.host, self.device, self.bindings = [], [], []
        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            host = cuda.pagelocked_empty(int(np.prod(shape)), np.float32)
            device = cuda.mem_alloc(host.nbytes)
            self.host.append((host, shape, self.engine.binding_is_input(i)))
            self.device.append(device)
            self.bindings.append(int(device))
        self.stream = cuda.Stream()
        self.ms = 0.0                                   # time of the last detect()

    def detect(self, frame, conf=CONF):
        """BGR frame -> [(name, score, (x1, y1, x2, y2) in frame pixels)], best first."""

        start = time.time()
        h, w = frame.shape[:2]
        scale = min(SIZE / w, SIZE / h)                 # letterbox: keep the shape, pad with grey
        nw, nh = int(round(w * scale)), int(round(h * scale))
        px, py = (SIZE - nw) // 2, (SIZE - nh) // 2
        canvas = np.full((SIZE, SIZE, 3), 114, np.uint8)
        canvas[py:py + nh, px:px + nw] = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
        blob = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0   # RGB, CHW, 0-1

        outputs = []
        for (host, shape, is_input), device in zip(self.host, self.device):
            if is_input:
                np.copyto(host, blob.ravel())
                cuda.memcpy_htod_async(device, host, self.stream)
        self.context.execute_async_v2(self.bindings, self.stream.handle)
        for (host, shape, is_input), device in zip(self.host, self.device):
            if not is_input:
                cuda.memcpy_dtoh_async(host, device, self.stream)
                outputs.append(host.reshape(shape))
        self.stream.synchronize()

        out = outputs[0][0]                             # (4 + classes, boxes)
        if out.shape[0] > out.shape[1]:
            out = out.T
        scores = out[4:]
        cls = scores.argmax(axis=0)
        best = scores.max(axis=0)
        keep = best >= conf
        found = []
        if keep.any():
            cx, cy, bw, bh = out[0][keep], out[1][keep], out[2][keep], out[3][keep]
            x1 = (cx - bw / 2 - px) / scale
            y1 = (cy - bh / 2 - py) / scale
            boxes = [[float(a), float(b), float(c), float(d)] for a, b, c, d in
                     zip(x1, y1, bw / scale, bh / scale)]
            score_list = [float(s) for s in best[keep]]
            idx = cv2.dnn.NMSBoxes(boxes, score_list, conf, NMS_IOU)
            for i in np.array(idx).reshape(-1):
                x, y, bw_, bh_ = boxes[i]
                name = NAMES[cls[keep][i]] if cls[keep][i] < len(NAMES) else str(cls[keep][i])
                found.append((name, score_list[i], (int(max(x, 0)), int(max(y, 0)),
                                                    int(min(x + bw_, w - 1)), int(min(y + bh_, h - 1)))))
        found.sort(key=lambda s: -s[1])
        self.ms = (time.time() - start) * 1000
        return found


class SignThread(threading.Thread):
    """Runs SignDetector on the newest submitted frame every EVERY_S seconds, in its
    own thread with its own CUDA context, so the lane loop never waits for it."""

    EVERY_S = 0.2

    def __init__(self, engine_path=ENGINE):
        super().__init__(daemon=True)
        self.engine_path = engine_path
        self._frame = None
        self._last_submit = 0.0
        self._signs, self._when = [], 0.0
        self.ms = 0.0
        self.error = None
        self._running = True
        self.start()

    def stop(self):
        """Call before the program ends: frees the GPU context (pycuda aborts otherwise)."""
        self._running = False
        self.join(timeout=3)

    def submit(self, frame):
        now = time.time()
        if now - self._last_submit >= self.EVERY_S:
            self._frame = frame.copy()
            self._last_submit = now

    def latest(self, max_age=1.0):
        """Signs of the last detection, if it is recent."""
        return self._signs if time.time() - self._when <= max_age else []

    def run(self):
        cuda.init()
        context = cuda.Device(0).make_context()
        try:
            detector = SignDetector(self.engine_path)
            while self._running:
                frame, self._frame = self._frame, None
                if frame is None:
                    time.sleep(0.02)
                    continue
                self._signs = detector.detect(frame)
                self._when = time.time()
                self.ms = detector.ms
        except Exception as e:                              # no engine, GPU trouble: just no signs
            self.error = str(e)
            print("Signs off:", e)
        finally:
            detector = None                                 # free the engine inside the context
            context.pop()
            context.detach()


def draw_signs(vis, signs):
    for name, score, (x1, y1, x2, y2) in signs:
        cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 255), 2)
        cv2.putText(vis, "%s %.2f" % (name, score), (x1, max(y1 - 6, 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", default="0", help="camera index, video or picture")
    parser.add_argument("--frames", type=int, default=0, help="stop after this many (0 = all / until Ctrl+C)")
    parser.add_argument("--save", action="store_true", help="save frames with signs to snapshots/signs_*.jpg")
    parser.add_argument("--conf", type=float, default=CONF)
    args = parser.parse_args()

    import pycuda.autoinit  # noqa: F401  (CUDA context for this script)
    detector = SignDetector()
    if args.source.lower().endswith((".png", ".jpg", ".jpeg")):
        frames = iter([cv2.imread(args.source)])
    else:
        import lane_lib as L
        cap = L.open_camera(args.source) if args.source.isdigit() else cv2.VideoCapture(args.source)
        def from_cap():
            while True:
                ok, f = cap.read() if not args.source.isdigit() else (True, L.read_frame(cap))
                if not ok or f is None:
                    return
                yield f
        frames = from_cap()

    count, saved, times = 0, 0, []
    try:
        for frame in frames:
            signs = detector.detect(frame, args.conf)
            times.append(detector.ms)
            if signs:
                print("frame %d: %s  (%.0f ms)" % (count, ", ".join("%s %.2f" % (n, s) for n, s, _ in signs), detector.ms))
                if args.save and saved < 200:
                    vis = frame.copy()
                    draw_signs(vis, signs)
                    cv2.imwrite("snapshots/signs_%04d.jpg" % count, vis)
                    saved += 1
            count += 1
            if args.frames and count >= args.frames:
                break
    except KeyboardInterrupt:
        pass
    if times:
        t = sorted(times[1:] or times)                  # the first call is slow (warm-up)
        print("%d frames, %.1f ms per frame (median), %.1f ms worst" % (count, t[len(t) // 2], t[-1]))
