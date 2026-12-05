#!/usr/bin/env bash
# INSIDE the Gazebo container (called by mission_inside.sh, mission "web", flag web_gazebo): serve the website on the live
# stack until stopped. INC-2026-12-05-02: PYTHONPATH is PREPENDED (ROS's own entries stay: rclpy), the server must answer
# /api/health within WEB_UP_TIMEOUT s, and a server that dies or never answers ends the run NON-ZERO with a clear message
# (a crash can never print PASS). A stop by signal (Ctrl+C / docker stop) is a clean exit 0.
# Env: WORLD, OUT, GURDY4_RUN_FLAGS, WEB_BUNDLE; WEB_SERVER_CMD / WEB_PORT / WEB_UP_TIMEOUT (tests).
set -uo pipefail
PORT=${WEB_PORT:-8090}
step() { echo "[web $(date +%H:%M:%S)] $*"; }
export PYTHONPATH="ros2_ws/src/gurdy4_flight:ros2_ws/src/gurdy4_walk:ros2_ws/src/gurdy4_modes:.${PYTHONPATH:+:$PYTHONPATH}"
CMD=${WEB_SERVER_CMD:-python3 -m gurdy4_web.server --backend gazebo --world ${WORLD:-lab4_air_fetch} --bind 0.0.0.0 --port $PORT --flags ${GURDY4_RUN_FLAGS:-} ${WEB_BUNDLE:-}}
LOG="${OUT:-/tmp}/web.log"
STOPPED=0
on_signal() { STOPPED=1; [ -n "${SPID:-}" ] && kill -INT "$SPID" 2>/dev/null; }
trap on_signal INT TERM
bash -c "$CMD" > "$LOG" 2>&1 &
SPID=$!
UP=0
for i in $(seq 1 "${WEB_UP_TIMEOUT:-180}"); do
  if ! kill -0 "$SPID" 2>/dev/null; then break; fi
  if python3 -c "import urllib.request,sys; urllib.request.urlopen('http://127.0.0.1:$PORT/api/health', timeout=2)" 2>/dev/null; then UP=1; break; fi
  sleep 1
done
if [ "$UP" != 1 ]; then
  if kill -0 "$SPID" 2>/dev/null; then
    kill "$SPID" 2>/dev/null
    step "WEB SERVER NEVER ANSWERED on port $PORT within ${WEB_UP_TIMEOUT:-180} s (log $LOG):"; tail -15 "$LOG"; exit 2
  fi
  wait "$SPID"; RC=$?
  step "WEB SERVER DIED at start (rc=$RC, log $LOG):"; tail -15 "$LOG"; exit 2
fi
step "WEB UP on port $PORT"
wait "$SPID"; RC=$?
while [ "$STOPPED" = 1 ] && kill -0 "$SPID" 2>/dev/null; do wait "$SPID"; RC=$?; done
if [ "$STOPPED" = 1 ]; then step "website stopped (signal)"; exit 0; fi
step "WEB SERVER DIED while serving (rc=$RC, log $LOG):"; tail -15 "$LOG"; exit 2
