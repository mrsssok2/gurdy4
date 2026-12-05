#!/usr/bin/env bash
# Gurdy 4.0 website on the REAL Gazebo robot (flags web_ui + web_gazebo, this run only): the same page, the backend is
# the ROS 2 stack (mode manager, flight agent, claw) in Gazebo (lab4_air_fetch, claw set-up); the map shows the live
# Gazebo pose; E-STOP = the real e-stop (air: emergency landing). Takes the shared GPU lock for its WHOLE run.
#   scripts/start_web_robot.sh [voice|voice_gpu] [camera]      -> prints http://localhost:8090/#token=...; Ctrl+C stops it
#   voice      + flag web_voice: Gurdy 3.0's speech service (Whisper on the CPU) in its own container on the private
#              docker network gurdy4_web_net (Gurdy 3.0 code mounted read-only)
#   voice_gpu  the same with Whisper on the GPU (inside this run's lock)
#   camera     belly camera on (320 x 240) + the page's camera panel
#   PORT=8091 scripts/start_web_robot.sh
set -uo pipefail
export PY="${PY:-.venv/bin/python}"     # the offline dry run needs this repo's venv (scipy for the brain map)
cd "$(dirname "$0")/.."
VOICE="" CAM=0 PORT=${PORT:-8090} NET=gurdy4_web_net SP=gurdy4_speech_web
for a in "$@"; do case "$a" in voice) VOICE=cpu ;; voice_gpu) VOICE=gpu ;; camera) CAM=1 ;;
  *) echo "unknown argument: $a (voice | voice_gpu | camera)"; exit 2 ;; esac; done
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock web_robot                                 # Gazebo (+ Whisper on the GPU): the whole run
export GURDY4_WEB_TOKEN="${GURDY4_WEB_TOKEN:-$(python3 -c 'import secrets;print(secrets.token_urlsafe(18))')}"
docker network inspect "$NET" > /dev/null 2>&1 || docker network create "$NET" > /dev/null
WFLAGS="web_ui web_gazebo"
cleanup() { docker rm -f "$SP" > /dev/null 2>&1; true; }
trap cleanup EXIT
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
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre brain_ground_backend $WFLAGS"
export WEB_BUNDLE="$(sed -n 's/^FLAGS="\${FLAGS-\(.*\)}"$/\1/p' scripts/redteam_heldout_v9.sh)"
export GURDY4_WEB_CAMERA=$CAM GURDY4_WEB_HOST_PORT=$PORT GZ_DOCKER_NET=$NET GZ_PUBLISH="-p 127.0.0.1:$PORT:8090" GZ_TIMEOUT_S=${GZ_TIMEOUT_S:-43200}
echo "open:  http://localhost:$PORT/#token=$GURDY4_WEB_TOKEN   (after the build + Gazebo start, about 2 min)"
echo "stop:  Ctrl+C (Gazebo, the website and the speech container stop; the GPU lock is released)"
( source scripts/lib_gz_test.sh; gz_test_main web_robot web ); RC=$?
if [ "$RC" != 0 ]; then
  echo "WEBSITE FAILED (rc=$RC): the web server died or never answered; see the last results/web_robot/<stamp>/web.log" >&2
fi
exit "$RC"
