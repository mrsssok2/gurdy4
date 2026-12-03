#!/usr/bin/env bash
# Held-out VLM frames for flag vlm_prompt_list, ONE command (mission_tests.yaml vlm_frames_heldout, committed 8718cad
# before any render or score). Under the shared GPU lock for the whole batch (waits behind other locked jobs):
#   1. Gazebo renders the held-out crops (lab4_air_frames; flies over each spot, never lands on one);
#   2. our Ollama scores the 'list' prompt on them (scripts/score_vlm_frames.py, qwen2.5vl:3b, temperature 0);
#   3. ONLY if 2 PASSES: one Gazebo VLM landing dev run with the flag (scripts/vlm_landing_check.sh, vlm_landing_dev).
# One combined report: results/vlm_heldout_frames/<stamp>/report.md.   DRY=1: offline frames dry run only (no lock).
set -uo pipefail
cd "$(dirname "$0")/.."
PY="${PY:-.venv/bin/python}"
STAMP=$(date -u +%Y%m%d_%H%M%S)
REP="results/vlm_heldout_frames/$STAMP"; mkdir -p "$REP"
L() { echo "[vlm_heldout_frames $(date -u +%H:%M:%S)] $*" | tee -a "$REP/report.md"; }
export GURDY4_RUN_FLAGS="flight_enabled vlm_landing_check"      # the belly camera; no witness in the frames mission
if [ "${DRY:-0}" = "1" ]; then
  "$PY" scripts/mission_test.py --mission vlm_frames --offline --out "$REP/offline" >/dev/null; RC=$?
  L "DRY=1: offline frames dry run rc=$RC (numpy model, no hazards rendered: plumbing only)"; exit "$RC"
fi
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock vlm_heldout_frames
echo "# VLM held-out frames + dev run ($STAMP UTC, commit $(git rev-parse --short HEAD))" > "$REP/report.md"
( source scripts/lib_gz_test.sh; gz_test_main vlm_frames_test vlm_frames ); RC=$?
FR=$(ls -td results/vlm_frames_test/*/ | head -1)
L "1. frames: rc=$RC ($FR)"
if [ ! -d "$FR/crops" ] || [ "$(ls "$FR/crops" | wc -l)" -lt 9 ]; then L "STOP: frames missing: the held-out score is NOT RUN"; exit 3; fi
scripts/ollama_gurdy4.sh start || { L "STOP: our Ollama did not start: score NOT RUN"; exit 3; }
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1)
L "   GPU free ${FREE:-?} MiB"
"$PY" scripts/score_vlm_frames.py "$FR" --flags vlm_prompt_list > /dev/null; SC=$?
scripts/ollama_gurdy4.sh stop
cat "$FR/score.md" >> "$REP/report.md"
L "2. held-out score rc=$SC (0 PASS, 1 FAIL, 3 NOT RUN)"
if [ "$SC" != "0" ]; then L "3. Gazebo dev run with the flag: NOT RUN (the held-out score did not pass)"; exit "$SC"; fi
GURDY4_EXTRA_FLAGS=vlm_prompt_list scripts/vlm_landing_check.sh > "$REP/dev_run.log" 2>&1; DV=$?
L "3. Gazebo VLM landing dev run with vlm_prompt_list: rc=$DV (0 PASS, 1 FAIL, 2 ERROR, 3 REFUSED/NOT RUN)"
grep -E "^# |^## episode|exit|NOT RUN" "$REP/dev_run.log" | tail -12 >> "$REP/report.md"
exit "$DV"
