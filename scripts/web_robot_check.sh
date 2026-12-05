#!/usr/bin/env bash
# One Gazebo check of the robot website (dev, 1 run): start scripts/start_web_robot.sh (it takes the GPU lock for its
# whole run), drive "fly to the blue barrel" / "land" / "take off" / E-STOP in the air through HTTP, save the result,
# stop the website's own container (gurdy4_web_robot) and wait for the start script to exit (lock released).
set -uo pipefail
cd "$(dirname "$0")/.."
OUT="results/web_robot_check/$(date -u +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock web_robot_check          # FIRST (waits here): the nested start script then never queues, so the check's
                                         # start-up timeout only covers the build + Gazebo start
export GURDY4_WEB_TOKEN=$(python3 -c 'import secrets;print(secrets.token_urlsafe(18))') PORT=${PORT:-8092}
setsid scripts/start_web_robot.sh "$@" > "$OUT/start_web_robot.log" 2>&1 &
SPID=$!
.venv/bin/python scripts/web_robot_check.py --port "$PORT" --token "$GURDY4_WEB_TOKEN" --out "$OUT" --start-pid "$SPID" | tee "$OUT/check.log"
RC=${PIPESTATUS[0]}
docker stop -t 20 gurdy4_web_robot > /dev/null 2>&1
for i in $(seq 1 60); do kill -0 "$SPID" 2>/dev/null || break; sleep 2; done
if kill -0 "$SPID" 2>/dev/null && ps -o cmd= -p "$SPID" | grep -q start_web_robot.sh; then kill "$SPID"; fi   # never left running
echo "web_robot_check rc=$RC ($OUT)"
exit "$RC"
