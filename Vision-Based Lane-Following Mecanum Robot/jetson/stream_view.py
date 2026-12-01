# Phone / laptop view: live video + buttons over Wi-Fi (Flask).
#
# Used by step1_camera.py and lane_live.py:
#   server = StreamView(["Record", "Snapshot"])   button names; the first one is the Record toggle
#   server.start()                               prints http://<ip>:5000
#   server.set_frame(image)                      every frame (only every 2nd is encoded)
#   for name in server.pressed(): ...            buttons pressed since the last call
#   server.status.update(fps=..., message=..., recording=..., seconds=...)
#
# Drive pad (StreamView(..., drive=True)): the robot moves only while a pad
# button is held. The page repeats the command every 0.15 s; drive_command()
# returns None once the last one is older than 0.3 s (finger lifted, phone
# asleep, Wi-Fi gone), and the caller then sends zeros to the Mega.
# The STOP cell sends "halt": counted in server.halts, so a caller running
# an automatic move can cancel it.
#
# Sliders: StreamView(..., sliders=[("speed", "Speed cm/s", 5, 30, 1, 15)])
# shows a slider; the current value is in server.settings["speed"].
#
# Questions: server.ask("T junction - which way?", ["Left", "Right"]) shows
# big buttons under the video; server.choices() returns the answers;
# server.ask(None) hides the question.

import queue
import socket
import threading
import time

import cv2

PORT = 5000
STREAM_EVERY = 2           # encode every 2nd frame (~15 fps) to save CPU
JPEG_QUALITY = 70
DRIVE_MAX_AGE = 0.3        # s, a drive command older than this means "stop"

# Drive pad layout: (command, label); None = empty cell
PAD = [("rotl", "&#10226;"), ("fwd", "&#9650;"), ("rotr", "&#10227;"),
       ("left", "&#9664;"), ("stop", "STOP"), ("right", "&#9654;"),
       None, ("back", "&#9660;"), None]       # "stop" is sent as "halt"

PAGE = """<!doctype html>
<html><head><meta name="viewport" content="width=device-width, initial-scale=1">
<title>%(title)s</title>
<style>
  body { margin: 0; padding: 12px; background: #111; color: #eee; font-family: sans-serif; }
  img { width: 100%%; max-width: 640px; display: block; border-radius: 6px; }
  .row { display: flex; gap: 10px; margin: 12px 0; max-width: 640px; }
  button { flex: 1; padding: 18px 6px; font-size: 18px; border: 0; border-radius: 8px; color: #fff; background: #2c7be5; }
  .row button:first-child { background: #c0392b; }
  .pad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 640px; margin: 12px 0; }
  .pad button { padding: 22px 0; font-size: 26px; background: #444; touch-action: none;
                user-select: none; -webkit-user-select: none; -webkit-touch-callout: none; }
  .pad button:active { background: #27ae60; }
  .pad .stop { background: #c0392b; font-size: 18px; }
  #status { font-size: 15px; line-height: 1.5; }
  #ask { max-width: 640px; margin: 12px 0; padding: 10px; border-radius: 8px; background: #7d5a00; }
  #ask .q { font-size: 18px; margin-bottom: 8px; }
  #ask button { background: #f39c12; font-size: 22px; padding: 22px 6px; }
  .slider { display: flex; gap: 10px; align-items: center; max-width: 640px; margin: 12px 0; font-size: 17px; }
  .slider input { flex: 1; height: 34px; }
</style></head><body>
<img src="/video">
<div id="ask" hidden><div class="q"></div><div class="row" style="margin:0"></div></div>
%(pad)s%(sliders)s<div class="row">%(buttons)s</div>
<div id="status">...</div>
<script>
function send(name) { fetch('/press/' + name, {method: 'POST'}); }
function setValue(name, v) { fetch('/set/' + name + '/' + v, {method: 'POST'}); }
var holdTimer = null;
function driveStart(e, cmd) {
  e.preventDefault(); clearInterval(holdTimer);
  fetch('/drive/' + cmd, {method: 'POST'});
  holdTimer = setInterval(function () { fetch('/drive/' + cmd, {method: 'POST'}); }, 150);
}
function driveStop() { clearInterval(holdTimer); holdTimer = null; fetch('/drive/stop', {method: 'POST'}); }
document.addEventListener('contextmenu', function (e) { if (e.target.closest('.pad')) e.preventDefault(); });
document.addEventListener('visibilitychange', driveStop);
var asked = '';
var ARROWS = {Left: '←', Straight: '↑', Right: '→'};   // shown on the answer buttons
function showAsk(s) {
  var box = document.getElementById('ask'), key = s.ask ? s.question + s.ask.join() : '';
  if (key === asked) return;
  asked = key; box.hidden = !s.ask;
  if (!s.ask) return;
  box.querySelector('.q').textContent = s.question;
  var row = box.querySelector('.row');
  row.innerHTML = '';
  s.ask.forEach(function (o) {
    var b = document.createElement('button');
    b.textContent = (ARROWS[o] ? ARROWS[o] + ' ' : '') + o;
    b.onclick = function () { fetch('/choose/' + encodeURIComponent(o), {method: 'POST'}); };
    row.appendChild(b);
  });
}
function poll() {
  fetch('/status').then(r => r.json()).then(s => {
    showAsk(s);
    var a = document.querySelector('[data-name="Auto"]');   // Auto button shows the mode
    if (a) { a.textContent = s.auto ? 'AUTO ON' : 'Auto'; a.style.background = s.auto ? '#27ae60' : ''; }
    var rec = document.getElementById('b0');      // the first button is always Record
    rec.textContent = s.recording ? 'Stop (' + s.seconds + ' s)' : rec.dataset.name;
    document.getElementById('status').innerHTML = 'FPS ' + s.fps + '<br>' + s.message;
  }).catch(() => { document.getElementById('status').textContent = 'No connection to the Nano'; });
}
setInterval(poll, 500); poll();
</script></body></html>"""


def wifi_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))      # no packet is sent; just picks the Wi-Fi address
        return s.getsockname()[0]
    except OSError:
        return "<nano-ip>"
    finally:
        s.close()


class StreamView:

    def __init__(self, buttons, title="Robot camera", drive=False, sliders=()):
        self.buttons = buttons
        self.sliders = list(sliders)          # (name, label, min, max, step, value)
        self.settings = {name: float(value) for name, _, _, _, _, value in self.sliders}
        self.title = title
        self.drive = drive
        self._drive = ("stop", 0.0)          # last drive command and when it arrived
        self.status = {"recording": False, "seconds": 0, "fps": 0.0, "message": "Ready", "ask": None, "question": "",
                       "auto": False}
        self.halts = 0                       # times STOP was pressed
        self._choices = queue.Queue()
        self._jpeg = None
        self._lock = threading.Lock()
        self._pressed = queue.Queue()
        self._count = 0

    def start(self):
        from flask import Flask, Response, jsonify

        app = Flask(__name__)
        buttons_html = "".join('<button id="b%d" data-name="%s" onclick="send(\'%d\')">%s</button>'
                               % (i, name, i, name) for i, name in enumerate(self.buttons))
        pad_html = ""
        if self.drive:
            cells = []
            for cell in PAD:
                if cell is None:
                    cells.append("<span></span>")
                else:
                    cmd, label = cell
                    cmd = "halt" if cmd == "stop" else cmd
                    cells.append('<button class="%s" onpointerdown="driveStart(event, \'%s\')" onpointerup="driveStop()" '
                                 'onpointerleave="driveStop()" onpointercancel="driveStop()">%s</button>'
                                 % ("stop" if cmd == "halt" else "", cmd, label))
            pad_html = '<div class="pad">%s</div>\n' % "".join(cells)
        sliders_html = "".join(
            '<div class="slider"><span>%s</span><input type="range" min="%s" max="%s" step="%s" value="%s" '
            'oninput="this.nextSibling.textContent = this.value" onchange="setValue(\'%s\', this.value)">'
            '<span>%s</span></div>' % (label, lo, hi, step, value, name, value)
            for name, label, lo, hi, step, value in self.sliders)
        page = PAGE % {"title": self.title, "buttons": buttons_html, "pad": pad_html, "sliders": sliders_html}

        @app.route("/")
        def index():
            return page

        @app.route("/video")
        def video():
            def frames():
                last = None
                while True:
                    with self._lock:
                        jpeg = self._jpeg
                    if jpeg is not None and jpeg is not last:
                        last = jpeg
                        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                    time.sleep(0.03)
            return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=frame")

        @app.route("/press/<int:index>", methods=["POST"])
        def press(index):
            if 0 <= index < len(self.buttons):
                self._pressed.put(self.buttons[index])
            return "ok"

        @app.route("/drive/<cmd>", methods=["POST"])
        def drive(cmd):
            if cmd == "halt":
                self.halts += 1
            self._drive = (cmd, time.time())
            return "ok"

        @app.route("/set/<name>/<value>", methods=["POST"])
        def set_value(name, value):
            if name in self.settings:
                try:
                    self.settings[name] = float(value)
                except ValueError:
                    pass
            return "ok"

        @app.route("/choose/<name>", methods=["POST"])
        def choose(name):
            if self.status["ask"] and name in self.status["ask"]:
                self._choices.put(name)
            return "ok"

        @app.route("/status")
        def get_status():
            return jsonify(self.status)

        threading.Thread(target=lambda: app.run(host="0.0.0.0", port=PORT, threaded=True),
                         daemon=True).start()
        print(f"Phone view: http://{wifi_ip()}:{PORT}")

    def set_frame(self, image):
        self._count += 1
        if self._count % STREAM_EVERY:
            return
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self._lock:
                self._jpeg = jpeg.tobytes()

    def drive_command(self):
        """Drive pad button held right now ("fwd", "rotl", ...), or None."""
        cmd, t = self._drive
        if cmd in ("stop", "halt") or time.time() - t > DRIVE_MAX_AGE:
            return None
        return cmd

    def ask(self, question, options=None):
        """Shows a question with one button per option; ask(None) hides it."""
        self.status["question"] = question or ""
        self.status["ask"] = list(options) if question and options else None
        while not self._choices.empty():         # forget answers to an older question
            self._choices.get()

    def choices(self):
        """Answers given since the last call."""
        names = []
        while not self._choices.empty():
            names.append(self._choices.get())
        return names

    def pressed(self):
        """Names of the buttons pressed since the last call."""
        names = []
        while not self._pressed.empty():
            names.append(self._pressed.get())
        return names
