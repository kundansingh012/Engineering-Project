#!/bin/bash
# Phone / laptop view that keeps running after the terminal, SSH window or
# monitor is gone. Only one can run at a time (they share the camera).
#
#   ./stream.sh start    camera view (step1_camera.py: Record, Snapshot)
#   ./stream.sh lanes    live lane detection, v1 (lane_live.py)
#   ./stream.sh path     live lane detection, v2: Auto follows the centre path (lane_live_path.py)
#   ./stream.sh tilt     camera tilt guide (tilt_guide.py): line the camera up with the good runs
#   ./stream.sh stop     stop whichever is running (a recording is saved first)
#   ./stream.sh status   what is running, and the address

cd "$(dirname "$0")"
PORT=5000
PATTERN="^python3 -u (step1_camera.py --stream|lane_live.py|lane_live_path.py|tilt_guide.py)"   # only what launch() starts

ip_addr() { hostname -I | awk '{print $1}'; }

running() { pgrep -f "$PATTERN" > /dev/null; }

which_one() {
  if pgrep -f "^python3 -u tilt_guide.py" > /dev/null; then echo "camera tilt guide"
  elif pgrep -f "^python3 -u lane_live_path.py" > /dev/null; then echo "lane detection v2 (centre path)"
  elif pgrep -f "^python3 -u lane_live.py" > /dev/null; then echo "lane detection v1"
  else echo "camera view"; fi
}

stop_it() {
  local before=$(wc -l < stream.log 2>/dev/null || echo 0)
  pkill -INT -f "$PATTERN"     # Ctrl+C: closes the recording properly
  for i in $(seq 1 20); do running || break; sleep 0.25; done
  if running; then
    echo "Did not stop on Ctrl+C - forcing it (a recording may not be closed)"
    pkill -TERM -f "$PATTERN"
    sleep 1
  fi
  tail -n +$((before + 1)) stream.log 2>/dev/null | grep "Stopped recording"   # only from this stop
}

launch() {
  if running; then
    echo "Stopping the $(which_one) first..."
    stop_it
  fi
  nohup python3 -u "$@" > stream.log 2>&1 &
  for i in $(seq 1 30); do
    curl -s -m 1 -o /dev/null "http://localhost:$PORT/status" && break
    sleep 0.5
  done
  if running; then
    echo "Started the $(which_one). Open on phone / laptop:  http://$(ip_addr):$PORT"
    echo "(type http:// - not https://)"
  else
    echo "Failed to start. Last lines of stream.log:"
    grep -v WARN stream.log | tail -5
    exit 1
  fi
}

case "$1" in
  start)
    launch step1_camera.py --stream --no-window
    ;;
  lanes)
    launch lane_live.py
    ;;
  path)
    launch lane_live_path.py
    ;;
  tilt)
    launch tilt_guide.py
    ;;
  stop)
    if ! running; then
      echo "Not running."
      exit 0
    fi
    stop_it
    echo "Stopped."
    ;;
  status)
    if running; then
      echo "Running ($(which_one)): http://$(ip_addr):$PORT"
    else
      echo "Not running."
    fi
    echo "Wi-Fi: $(nmcli -t -f ACTIVE,SSID dev wifi | grep '^yes' | cut -d: -f2)   IP: $(ip_addr)"
    ;;
  *)
    echo "Usage: ./stream.sh start | lanes | path | tilt | stop | status"
    exit 1
    ;;
esac
