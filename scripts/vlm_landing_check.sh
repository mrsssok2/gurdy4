#!/usr/bin/env bash
# Gazebo VLM landing check, DEV run, ONE command (flag vlm_landing_check + flight_enabled ON FOR THIS RUN ONLY;
# docs/vlm_landing_check.md). lab4_air_landing = lab4_air + hazards that are NOT in the map; per spot the robot takes off,
# flies at 1.0 m, hovers, and the camera model (qwen2.5vl:3b on gurdy4's own Ollama) may only REFUSE the landing.
# Scenario + thresholds: mission_tests.yaml vlm_landing_dev (committed before any code or run). Rigid legs (rule 5).
#   scripts/vlm_landing_check.sh            # waits for the shared GPU lock (whole run: Ollama + Gazebo)
#   DRY=1 scripts/vlm_landing_check.sh      # preflight + offline dry run (numpy model, GROUND-TRUTH witness), no lock
#   VLM_MODEL=moondream MIN_FREE_MIB=3300 scripts/vlm_landing_check.sh    # the smaller model
# The container cannot reach a 127.0.0.1 Ollama (Docker Desktop, no docker0): it writes each crop into
# results/vlm_landing_check/bridge_<stamp>/ (the bind-mounted repo) and scripts/vlm_bridge.py answers from the host.
set -uo pipefail
cd "$(dirname "$0")/.."
export GURDY4_RUN_FLAGS="flight_enabled vlm_landing_check"
export PY="${PY:-.venv/bin/python}"
MODEL="${VLM_MODEL:-qwen2.5vl:3b}"
MIN_FREE_MIB="${MIN_FREE_MIB:-5200}"      # qwen2.5vl:3b peak 4906 MiB (Gurdy 3.0 eval, 2026-11-29); Gazebo renders on the CPU
if [ "${DRY:-0}" = "1" ]; then
  source scripts/lib_gz_test.sh
  gz_test_main vlm_landing_check landing  # stops after the offline dry run (no Docker, no lock, no Ollama)
fi
L() { echo "[vlm_landing_check $(date -u +%H:%M:%S)] $*"; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock vlm_landing_check         # the WHOLE run (Ollama on the GPU + Gazebo); nested gz_test_main does not wait
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1)
if [ "${FREE:-0}" -lt "$MIN_FREE_MIB" ]; then L "NOT RUN: GPU free ${FREE:-?} MiB < $MIN_FREE_MIB for $MODEL"; exit 3; fi
BRIDGE="results/vlm_landing_check/bridge_$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$BRIDGE"
BRIDGE_PID=""
cleanup() {
  touch "$BRIDGE/STOP"
  if [ -n "$BRIDGE_PID" ] && ps -o cmd= -p "$BRIDGE_PID" 2>/dev/null | grep -q "vlm_bridge.py"; then
    sleep 1; ps -o cmd= -p "$BRIDGE_PID" 2>/dev/null | grep -q "vlm_bridge.py" && kill "$BRIDGE_PID"
  fi
  scripts/ollama_gurdy4.sh stop
}
trap cleanup EXIT
scripts/ollama_gurdy4.sh start || { L "NOT RUN: our Ollama did not start"; exit 3; }
L "warming $MODEL (GPU free $FREE MiB)"
"$PY" - "$MODEL" <<'PYEOF' || { L "NOT RUN: $MODEL did not answer (not in ~/ollama_models? nothing is pulled)"; exit 3; }
import sys
sys.path[:0] = ["ros2_ws/src/gurdy4_modes", "ros2_ws/src/gurdy4_walk"]
import numpy as np
from gurdy4_modes.landing_witness import OllamaVLM, PROMPT, parse_answer, png_bytes
t = OllamaVLM("http://127.0.0.1:11436", sys.argv[1], 120.0).ask(png_bytes(np.full((64, 64, 3), 150, np.uint8)), PROMPT)
print("warm-up answer parsed:", parse_answer(t) is not None)
PYEOF
"$PY" scripts/vlm_bridge.py "$BRIDGE" --model "$MODEL" > "$BRIDGE/bridge.log" 2>&1 &
BRIDGE_PID=$!
export GURDY4_VLM_BRIDGE="$BRIDGE"
L "bridge pid $BRIDGE_PID ($BRIDGE), model $MODEL"
( source scripts/lib_gz_test.sh; gz_test_main vlm_landing_check landing )
RC=$?
L "exit $RC (0 PASS, 1 FAIL, 2 error, 3 refused); crops + model answers: the run's crops/ and $BRIDGE"
exit "$RC"
