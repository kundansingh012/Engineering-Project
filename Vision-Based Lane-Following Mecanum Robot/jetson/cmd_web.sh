#!/bin/bash
# Temporary command page (cmd_web.py): drive by typed commands / buttons from
# the phone. Uses the camera, the Mega and port 5000 like the live lane page,
# so it stops that page (./stream.sh stop) before it starts.
#
#   ./cmd_web.sh start     open http://<nano-ip>:5000
#   ./cmd_web.sh stop
#   ./cmd_web.sh status

cd "$(dirname "$0")"
PATTERN="^python3 -u cmd_web.py"

case "$1" in
  start)
    ./stream.sh stop > /dev/null
    pkill -TERM -f "$PATTERN"; sleep 1
    nohup python3 -u cmd_web.py > cmd_web.log 2>&1 &
    for i in $(seq 1 30); do
      curl -s -m 1 -o /dev/null "http://localhost:5000/status" && break
      sleep 0.5
    done
    if pgrep -f "$PATTERN" > /dev/null; then
      echo "Command page running:  http://$(hostname -I | awk '{print $1}'):5000   (type http://)"
    else
      echo "Failed to start. Last lines of cmd_web.log:"; tail -5 cmd_web.log; exit 1
    fi ;;
  stop)
    pkill -TERM -f "$PATTERN" && echo "Stopped (motors off)." || echo "Not running." ;;
  status)
    pgrep -f "$PATTERN" > /dev/null && echo "Running: http://$(hostname -I | awk '{print $1}'):5000" || echo "Not running." ;;
  *)
    echo "Usage: ./cmd_web.sh start | stop | status" ;;
esac
