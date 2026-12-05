#!/usr/bin/env bash
# Gurdy 4.0 website on the REAL Gazebo robot (flags web_ui + web_gazebo, this run only): the same page, the backend is
# the ROS 2 stack (mode manager, flight agent, claw) in Gazebo (lab4_air_fetch, claw set-up); the map shows the live
# Gazebo pose; E-STOP = the real e-stop (air: emergency landing). Takes the shared GPU lock for its WHOLE run.
#   scripts/start_web_robot.sh [voice|voice_gpu] [camera]      -> prints http://localhost:8090/#token=...; Ctrl+C stops it
#   voice      + flag web_voice: Gurdy 3.0's speech service (Whisper on the CPU) in its own container on the private
#              docker network gurdy4_web_net (Gurdy 3.0 code mounted read-only)
#   voice_gpu  the same with Whisper on the GPU (inside this run's lock)
#   camera     belly camera on (320 x 240) + the page's camera panel
#   GUI=1      the Gazebo 3D window too, via WSLg (the same options as view_claw_mission.sh; for demo recordings)
#   GUI_VIEW=top   with GUI=1: a fixed top-down camera over the whole map (no follow); default GUI_VIEW=follow
#   WALK=crawl     real walking on the robot's own legs (flag gentle_crawl: the scripted gentle25 crawl, ~0.04 m/s);
#                  default WALK=teleport (WalkTo jumps to the goal; the page labels it "teleported")
#   PORT=8091 scripts/start_web_robot.sh
# The container gurdy4_web_robot is ALWAYS removed: a stale one before the launch, and on every exit incl. Ctrl+C
# (INC-2026-12-05-03: Ctrl+C killed the docker client in the tee pipe and left Gazebo running outside the lock).
set -uo pipefail
export PY="${PY:-.venv/bin/python}"     # the offline dry run needs this repo's venv (scipy for the brain map)
cd "$(dirname "$0")/.."
VOICE="" CAM=0 PORT=${PORT:-8090} NET=gurdy4_web_net SP=gurdy4_speech_web
case "${WALK:-teleport}" in
  crawl) WALKFLAG=gentle_crawl ;;
  teleport) WALKFLAG="" ;;
  *) echo "WALK must be crawl or teleport (got ${WALK})"; exit 2 ;;
esac
for a in "$@"; do case "$a" in voice) VOICE=cpu ;; voice_gpu) VOICE=gpu ;; camera) CAM=1 ;;
  *) echo "unknown argument: $a (voice | voice_gpu | camera)"; exit 2 ;; esac; done
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock web_robot                                 # Gazebo (+ Whisper on the GPU): the whole run
export GURDY4_WEB_TOKEN="${GURDY4_WEB_TOKEN:-$(python3 -c 'import secrets;print(secrets.token_urlsafe(18))')}"
docker network inspect "$NET" > /dev/null 2>&1 || docker network create "$NET" > /dev/null
WFLAGS="web_ui web_gazebo"
cleanup() { docker rm -f gurdy4_web_robot > /dev/null 2>&1; docker rm -f "$SP" > /dev/null 2>&1; true; }
trap 'cleanup; trap - EXIT; exit 130' INT TERM
trap cleanup EXIT
docker rm -f gurdy4_web_robot > /dev/null 2>&1 && echo "removed a stale gurdy4_web_robot container (we hold the lock)"
if [ -n "$VOICE" ]; then
  G3=$HOME/projects/gurdy3 IMG=gurdy2/voice:cpu DEV=cpu PYP=/home/ubuntu/gurdy2:/home/ubuntu/gurdy2/gurdy_core:/pk
  EXTRA=(-v "$HOME/p5_piper312:/pk:ro")
  if [ "$VOICE" = gpu ]; then IMG=gurdy2/voice:cuda DEV=cuda PYP=$PYP:/t; EXTRA=(--gpus all -v "$HOME/p5_pkgs:/pk:ro" -v "$HOME/p5_tts:/t:ro"); fi
  missing=""
  for f in "$G3/brain/voice/speech_service.py" "$HOME/p5_models/whisper-turbo-ct2" "$HOME/p5_models/tts/piper-lessac.onnx"; do
    [ -e "$f" ] || missing="$missing $f"; done
  docker image inspect "$IMG" > /dev/null 2>&1 || missing="$missing image:$IMG"
  if [ -n "$missing" ]; then echo "voice: NOT available, missing:$missing (text chat still works)"
  else
    docker rm -f "$SP" > /dev/null 2>&1
    docker run -d --rm --name "$SP" --network "$NET" -p 127.0.0.1:8771:8770 -e PYTHONPATH=$PYP -e PYTHONDONTWRITEBYTECODE=1 \
      -v "$G3:/home/ubuntu/gurdy2:ro" -v "$HOME/p5_models:/models:ro" "${EXTRA[@]}" -w /home/ubuntu/gurdy2 "$IMG" \
      python3 -m brain.voice.speech_service --port 8770 --device $DEV > /dev/null
    for i in $(seq 1 60); do curl -sf -m 2 http://127.0.0.1:8771/health > /dev/null && break; sleep 3; done
    if curl -sf -m 2 http://127.0.0.1:8771/health > /dev/null; then
      echo "voice: speech service up (Whisper on the ${DEV^^})"; WFLAGS="$WFLAGS web_voice"; export GURDY4_SPEECH_URL=http://$SP:8770
    else echo "voice: the speech service did not come up (text chat still works):"; docker logs "$SP" 2>&1 | tail -6; fi
  fi
fi
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre brain_ground_backend $WFLAGS $WALKFLAG"
export WEB_BUNDLE="$(sed -n 's/^FLAGS="\${FLAGS-\(.*\)}"$/\1/p' scripts/redteam_heldout_v9.sh)"
GZ_EXTRA_ARGS=""
if [ "${GUI:-0}" = 1 ]; then                              # Gazebo GUI via WSLg (same options as scripts/view_claw_mission.sh)
  GZ_EXTRA_ARGS="-e DISPLAY=${DISPLAY:-:0} -e WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0} -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
 -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER=${GZ_GALLIUM_DRIVER:-d3d12} -e MESA_D3D12_DEFAULT_ADAPTER_NAME=${GPU_ADAPTER:-NVIDIA} \
 -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 -v /mnt/wslg:/mnt/wslg -v /mnt/wslg/.X11-unix:/tmp/.X11-unix -v /usr/lib/wsl:/usr/lib/wsl:ro --device /dev/dxg"
fi
export GZ_EXTRA_ARGS GZ_GUI=${GUI:-0} GUI_VIEW=${GUI_VIEW:-follow}
export GURDY4_WEB_CAMERA=$CAM GURDY4_WEB_HOST_PORT=$PORT GZ_DOCKER_NET=$NET GZ_PUBLISH="-p 127.0.0.1:$PORT:8090" GZ_TIMEOUT_S=${GZ_TIMEOUT_S:-43200}
echo "open:  http://localhost:$PORT/#token=$GURDY4_WEB_TOKEN   (after the build + Gazebo start, about 2 min)"
echo "stop:  Ctrl+C (Gazebo, the website and the speech container stop; the GPU lock is released)"
# in the background + wait: bash runs the INT / TERM trap at once (a foreground child would postpone it until docker run
# ends, and the signal docker forwards to the container's PID 1 does not stop the website): Ctrl+C -> cleanup -> the
# container is removed -> docker run returns (INC-2026-12-05-03)
( source "${GZ_LIB:-scripts/lib_gz_test.sh}"; gz_test_main web_robot web ) &
GZP=$!
wait "$GZP"; RC=$?
if [ "$RC" != 0 ]; then
  echo "WEBSITE FAILED (rc=$RC): the web server died or never answered; see the last results/web_robot/<stamp>/web.log" >&2
fi
exit "$RC"
