#!/usr/bin/env bash
# Gurdy 4.0 web UI on the OFFLINE numpy robot (no Gazebo, no GPU): chat to the brain (flight + ground router), E-STOP,
# status, lab4_air map. Flag web_ui + the brain fix bundle + brain_ground_backend are on FOR THIS RUN ONLY (config/flags.yaml
# is not changed). Keyword parsing (no LLM). CPU, nice 19.
#   scripts/start_web.sh                 # http://localhost:8090/#token=...  (this PC only)
#   scripts/start_web.sh voice           # + hold-to-talk: needs Gurdy 3.0's speech service (Whisper on the GPU + Piper)
#                                        #   already running; GURDY4_SPEECH_URL=http://127.0.0.1:8770 (default). Takes the
#                                        #   shared GPU lock for the whole run. Without it: text chat only.
#   PORT=8091 BATTERY=35 AVOID="room D" scripts/start_web.sh
set -uo pipefail
cd "$(dirname "$0")/.."
PY="${PY:-.venv/bin/python}"
BUNDLE="$(sed -n 's/^FLAGS="\${FLAGS-\(.*\)}"$/\1/p' scripts/redteam_heldout_v9.sh)"
VOICE=false
for a in "$@"; do case "$a" in voice) VOICE=true ;; *) echo "unknown argument: $a (voice)"; exit 2 ;; esac; done
if $VOICE; then
  source scripts/lib_gpu_lock.sh && gurdy4_gpu_lock web_voice          # Whisper uses the GPU: one heavy job at a time
  export GURDY4_SPEECH_URL="${GURDY4_SPEECH_URL:-http://127.0.0.1:8770}"
  curl -sf -m 2 "$GURDY4_SPEECH_URL/health" >/dev/null || echo "WARNING: no speech service at $GURDY4_SPEECH_URL (start Gurdy 3.0's speech service there); text chat only"
fi
export GURDY4_WEB_TOKEN="${GURDY4_WEB_TOKEN:-$("$PY" -c 'import secrets;print(secrets.token_urlsafe(18))')}"
export PYTHONPATH="ros2_ws/src/gurdy4_flight:ros2_ws/src/gurdy4_walk:ros2_ws/src/gurdy4_modes:."
AV=(); [ -n "${AVOID:-}" ] && AV=(--avoid "$AVOID")
exec nice -n 19 "$PY" -m gurdy4_web.server --port "${PORT:-8090}" --battery "${BATTERY:-100}" "${AV[@]}" \
  --flags web_ui brain_ground_backend $BUNDLE
