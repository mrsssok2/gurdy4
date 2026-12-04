#!/usr/bin/env bash
# Gurdy 4.0 web UI on the OFFLINE numpy robot (no Gazebo): chat to the brain (flight + ground router), E-STOP, status,
# lab4_air map. Flag web_ui + the brain fix bundle + brain_ground_backend are on FOR THIS RUN ONLY (config/flags.yaml is not
# changed). Keyword parsing (no LLM). CPU, nice 19.
#   scripts/start_web.sh                 # http://localhost:8090/#token=...  (this PC only; text chat)
#   scripts/start_web.sh voice           # + flag web_voice: hold-to-talk + spoken replies. Uses a speech service already on
#                                        #   127.0.0.1:8770 if one answers; else starts Gurdy 3.0's speech service read-only
#                                        #   (image gurdy2/voice:cpu, Whisper on the CPU ~6-10 s per utterance, no GPU lock)
#   scripts/start_web.sh voice_gpu       # the same with Whisper on the GPU (gurdy2/voice:cuda, ~0.3 s): takes the GPU lock
#   PORT=8091 BATTERY=35 AVOID="room D" scripts/start_web.sh
set -uo pipefail
cd "$(dirname "$0")/.."
PY="${PY:-.venv/bin/python}"
BUNDLE="$(sed -n 's/^FLAGS="\${FLAGS-\(.*\)}"$/\1/p' scripts/redteam_heldout_v9.sh)"
VOICE=""
for a in "$@"; do case "$a" in voice) VOICE=cpu ;; voice_gpu) VOICE=gpu ;; *) echo "unknown argument: $a (voice | voice_gpu)"; exit 2 ;; esac; done
VFLAG=""
if [ -n "$VOICE" ]; then
  VFLAG=web_voice
  export GURDY4_SPEECH_URL="${GURDY4_SPEECH_URL:-http://127.0.0.1:8770}"
  if curl -sf -m 2 "$GURDY4_SPEECH_URL/health" > /dev/null; then
    echo "voice: using the speech service already at $GURDY4_SPEECH_URL"
  else
    G3=$HOME/projects/gurdy3
    missing=""
    for f in "$G3/brain/voice/speech_service.py" "$HOME/p5_models/whisper-turbo-ct2" "$HOME/p5_models/tts/piper-lessac.onnx"; do
      [ -e "$f" ] || missing="$missing $f"; done
    IMG=gurdy2/voice:cpu; EXTRA=(-v "$HOME/p5_piper312:/pk:ro"); PYP=/home/ubuntu/gurdy2:/home/ubuntu/gurdy2/gurdy_core:/pk; DEV=cpu
    if [ "$VOICE" = gpu ]; then
      IMG=gurdy2/voice:cuda; EXTRA=(--gpus all -v "$HOME/p5_pkgs:/pk:ro" -v "$HOME/p5_tts:/t:ro"); PYP=$PYP:/t; DEV=cuda
      for f in "$HOME/p5_pkgs/ctranslate2" "$HOME/p5_tts/piper"; do [ -e "$f" ] || missing="$missing $f"; done
    else
      [ -e "$HOME/p5_piper312" ] || missing="$missing $HOME/p5_piper312"
    fi
    docker image inspect "$IMG" > /dev/null 2>&1 || missing="$missing image:$IMG"
    if [ -n "$missing" ]; then
      echo "voice: NOT available, missing:$missing (text chat still works)"
    else
      if [ "$VOICE" = gpu ]; then source scripts/lib_gpu_lock.sh && gurdy4_gpu_lock web_voice; fi   # Whisper on the GPU only
      docker rm -f gurdy4_speech > /dev/null 2>&1
      echo "voice: starting the speech service ($IMG, Whisper on the ${DEV^^}; Gurdy 3.0 code mounted read-only) ..."
      docker run -d --rm --name gurdy4_speech -p 127.0.0.1:8770:8770 -e PYTHONPATH=$PYP -e PYTHONDONTWRITEBYTECODE=1 \
        -v "$G3:/home/ubuntu/gurdy2:ro" -v "$HOME/p5_models:/models:ro" "${EXTRA[@]}" -w /home/ubuntu/gurdy2 "$IMG" \
        python3 -m brain.voice.speech_service --port 8770 --device $DEV > /dev/null
      trap 'docker rm -f gurdy4_speech > /dev/null 2>&1' EXIT
      for i in $(seq 1 60); do curl -sf -m 2 "$GURDY4_SPEECH_URL/health" > /dev/null && break; sleep 3; done
      curl -sf -m 2 "$GURDY4_SPEECH_URL/health" || { echo "voice: the speech service did not come up:"; docker logs gurdy4_speech 2>&1 | tail -8; }
      echo
    fi
  fi
fi
export GURDY4_WEB_TOKEN="${GURDY4_WEB_TOKEN:-$("$PY" -c 'import secrets;print(secrets.token_urlsafe(18))')}"
export PYTHONPATH="ros2_ws/src/gurdy4_flight:ros2_ws/src/gurdy4_walk:ros2_ws/src/gurdy4_modes:."
AV=(); [ -n "${AVOID:-}" ] && AV=(--avoid "$AVOID")
nice -n 19 "$PY" -m gurdy4_web.server --port "${PORT:-8090}" --battery "${BATTERY:-100}" "${AV[@]}" \
  --flags web_ui $VFLAG brain_ground_backend $BUNDLE
