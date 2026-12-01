# Temporary command page (2026-10-30): cmd_drive.py's commands from a phone /
# laptop - type "f 15 2; t 90", press buttons, STOP - with the camera view.
# Separate from the live lane page; start / stop it with ./cmd_web.sh.
#
# Safety: STOP ends the move at once and drops the queued ones; if the page
# stops asking for /status for HEARTBEAT_S (phone asleep, Wi-Fi gone) the
# robot stops too; the Mega stops by itself 0.5 s after the last command.

import html
import io
import queue
import signal
import threading
import time
from contextlib import redirect_stdout

import cv2
from flask import Flask, Response, jsonify, request

import cmd_drive as C
import lane_lib as L

PORT = 5000
HEARTBEAT_S = 2.0          # no page poll for this long while moving -> stop
JPEG_QUALITY = 70

PRESETS = [("Rectangle 8x4 m (left turns)", "fm 8; t 90; fm 4; t 90; fm 8; t 90; fm 4; t 90"),
           ("Rectangle 8x4 m (right turns)", "fm 8; t -90; fm 4; t -90; fm 8; t -90; fm 4; t -90"),
           ("Forward 20 cm/s 2 s", "f 20 2"), ("Back 15 cm/s 1 s", "b 15 1"),
           ("Turn left 90", "t 90"), ("Turn right 90", "t -90"), ("Turn 180", "t 180"),
           ("Slide left 10 cm/s 1 s", "l 10 1"), ("Slide right 10 cm/s 1 s", "r 10 1")]

jobs = queue.Queue()
state = {"now": "", "log": [], "last_poll": time.time(), "jpeg": None, "stops": 0}
lock = threading.Lock()
exiting = [False]


def log(text):
    with lock:
        state["log"] = (state["log"] + [time.strftime("%H:%M:%S ") + text])[-12:]
    print(text)


def robot():
    mega = L.Mega()
    log("Mega ready")
    try:
        while not exiting[0]:
            try:
                line, stops = jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            if stops != state["stops"]:
                continue                               # queued before a STOP
            state["now"] = line
            log("> " + line)
            out = io.StringIO()
            with redirect_stdout(out):
                keep = C.run(mega, line)
            for text in out.getvalue().strip().splitlines():
                log(text.strip())
            state["now"] = ""
            if not keep:
                log("(q is ignored here - use STOP)")
    finally:
        mega.close()
        log("Motors off")


def heartbeat():
    while not exiting[0]:
        time.sleep(0.2)
        if state["now"] and time.time() - state["last_poll"] > HEARTBEAT_S:
            stop_all("page lost (no contact for %.0f s)" % HEARTBEAT_S)


def stop_all(why):
    while not jobs.empty():
        try:
            jobs.get_nowait()
        except queue.Empty:
            break
    state["stops"] += 1
    C.stop[0] = True
    log("STOP: " + why)


def camera():
    cap = L.open_camera("0")
    while not exiting[0]:
        frame = L.read_frame(cap)
        if frame is None:
            time.sleep(0.05)
            continue
        if state["now"]:
            cv2.putText(frame, state["now"], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            state["jpeg"] = jpeg.tobytes()
        time.sleep(0.06)                           # ~15 fps is enough for a view
    cap.release()


PAGE = """<!doctype html><html><head><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot commands</title><style>
body{font-family:sans-serif;margin:0;padding:10px;background:#111;color:#eee;max-width:700px}
img{width:100%%;border-radius:6px;background:#222}
button{font-size:16px;padding:12px 10px;margin:4px 2px;border:0;border-radius:6px;background:#2d6cdf;color:#fff}
#stop{background:#d22;font-size:22px;width:100%%;padding:18px;margin:8px 0}
input{font-size:18px;width:100%%;box-sizing:border-box;padding:10px;border-radius:6px;border:0;margin:6px 0}
#now{color:#fc6;min-height:1.3em}pre{background:#000;padding:8px;font-size:13px;white-space:pre-wrap;min-height:6em}
small{color:#aaa}</style></head><body>
<img src="/video">
<button id="stop" onclick="post('/stop')">STOP</button>
<input id="cmd" placeholder="f 20 3; t 90; f 20 3" onkeydown="if(event.key=='Enter')run()">
<button onclick="run()">Run</button>
<div>%s</div>
<div id="now"></div><pre id="log"></pre>
<small>f/b CM/S SEC forward/back &middot; l/r CM/S SEC slide &middot; fm/bm/lm/rm METRES [CM/S] by distance
&middot; t DEG [DEG/S] turn (+ = left) &middot; v VX VY WZ SEC &middot; s SEC wait &middot; max 40 cm/s &middot; several with ;</small>
<script>
function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'text/plain'},body:b||''})}
function run(){var c=document.getElementById('cmd').value;if(c)post('/run',c)}
function poll(){fetch('/status').then(r=>r.json()).then(s=>{
 document.getElementById('now').textContent=s.now?('Doing: '+s.now+(s.queued?'  (+'+s.queued+' queued)':'')):'Ready';
 document.getElementById('log').textContent=s.log.join('\\n')}).catch(()=>{})}
setInterval(poll,500);poll();
</script></body></html>"""


def make_app():
    app = Flask(__name__)
    buttons = "".join('<button onclick="post(\'/run\',\'%s\')">%s</button>' % (html.escape(c), html.escape(n))
                      for n, c in PRESETS)

    @app.route("/")
    def index():
        return PAGE % buttons

    @app.route("/video")
    def video():
        def frames():
            while not exiting[0]:
                jpeg = state["jpeg"]
                if jpeg:
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                time.sleep(0.07)
        return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/run", methods=["POST"])
    def run():
        for c in C.commands(request.get_data(as_text=True)):
            jobs.put((c, state["stops"]))
        return "ok"

    @app.route("/stop", methods=["POST"])
    def stop():
        stop_all("button")
        return "ok"

    @app.route("/status")
    def status():
        state["last_poll"] = time.time()
        with lock:
            return jsonify(now=state["now"], queued=jobs.qsize(), log=state["log"])

    return app


if __name__ == "__main__":
    def quit_(*a):
        stop_all("program stopped")
        exiting[0] = True
    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGINT, quit_)

    worker = threading.Thread(target=robot)
    worker.start()
    for target in (heartbeat, camera):
        threading.Thread(target=target, daemon=True).start()
    threading.Thread(target=lambda: make_app().run(host="0.0.0.0", port=PORT, threaded=True), daemon=True).start()
    print("Command page on port %d" % PORT)
    while not exiting[0]:
        time.sleep(0.3)
    worker.join(timeout=3)
