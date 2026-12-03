#!/usr/bin/env bash
# ONE Gazebo DEV batch for 2026-12-03 (user request 2026-12-02), 1 run each, thresholds committed before any run:
#   1. palm-stop claw with the belly camera  (scripts/claw_vision_test.sh; palm stop is default on)   claw_mission
#   2. VLN fetch                             (scripts/vln_fetch_test.sh)                               vln_fetch_dev
#   3. VLM landing check                     (scripts/vlm_landing_check.sh; our Ollama, qwen2.5vl:3b)  vlm_landing_dev
#   4. landing -> hover abort                (scripts/landing_abort_test.sh)                           landing_abort_hover_dev
#   5. wind_hold                             (scripts/wind_hold_test.sh; empty_wind + 1.0 N)           wind_hold_dev
# Waits for AFTER_PID (the last morning queue) to end, never starts before START (11:00 IST) and refuses unless it can
# END by END (17:00 IST); takes the shared lock ONCE (the nested scripts do not wait again), then the quiet wait while
# holding it; a run that no longer fits before END is skipped (NOT RUN, no time). A failed run does not stop the batch.
#   AFTER_PID=<pid> scripts/gazebo_batch_1203.sh     |   DRY=1 ... : each script's offline dry run only, no lock
cd "$(dirname "${BASH_SOURCE[0]}")/.."
START="${START:-2026-12-03T11:00:00+05:30}"; END="${END:-2026-12-03T17:00:00+05:30}"; POLL_S="${POLL_S:-30}"
EST_MIN=(${EST_MIN:-20 20 25 12 12})                 # per run, minutes (build + Gazebo + grading; the VLM run is longest)
MIN_TOTAL="${MIN_TOTAL:-$(( 10 + 20 + 20 + 25 + 12 + 12 ))}"   # quiet wait + all five
ITEMS=(claw_vision_test.sh vln_fetch_test.sh vlm_landing_check.sh landing_abort_test.sh wind_hold_test.sh)
B() { echo "$(date -u +%H:%M:%S) gazebo_batch_1203: $*"; }
OUT="results/gazebo_batch_1203/$(date -u +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
if [ -n "${AFTER_PID:-}" ]; then
  B "waiting for process $AFTER_PID (the last morning queue) to end first"
  while kill -0 "$AFTER_PID" 2>/dev/null; do sleep "$POLL_S"; done
fi
s=$(date -d "$START" +%s); e=$(date -d "$END" +%s)
B "waiting for $START"
while [ "$(date +%s)" -lt "$s" ]; do sleep "$POLL_S"; done
if [ $(( $(date +%s) + MIN_TOTAL * 60 )) -gt "$e" ]; then
  B "NOT RUN: about $MIN_TOTAL min would end after $END"; exit 5
fi
if [ "${DRY:-0}" != 1 ]; then
  source scripts/lib_gpu_lock.sh
  GPU_LOCK_TIMEOUT=$(( e - $(date +%s) - MIN_TOTAL * 60 )) gurdy4_gpu_lock gazebo_batch_1203
  B "lock: $(scripts/gpu_lock.sh status | head -1)"
  WQ_HOLDING_LOCK=1 WQ_DEADLINE=$(( e - (MIN_TOTAL - 10) * 60 )) scripts/wait_quiet.sh || { B "NOT RUN: not quiet in time"; exit 5; }
fi
k=0; SUMMARY=""
for item in "${ITEMS[@]}"; do
  need=${EST_MIN[$k]}; k=$((k + 1))
  if [ $(( $(date +%s) + need * 60 )) -gt "$e" ]; then
    B "$item: NOT RUN (no time before $END)"; SUMMARY+="$item NOT_RUN_no_time\n"; continue
  fi
  B "$item: start"
  if [ -n "${STUB:-}" ]; then "$STUB" "$item"; rc=$?
  else bash "scripts/$item" > "$OUT/${item%.sh}.log" 2>&1; rc=$?; fi
  w=$(case $rc in 0) echo PASS;; 1) echo FAIL;; 2) echo ERROR;; 3) echo REFUSED/NOT_RUN;; *) echo "rc$rc";; esac)
  B "$item: rc=$rc $w"; SUMMARY+="$item rc=$rc $w\n"
done
printf "%b" "$SUMMARY" | tee "$OUT/summary.txt"
B "done; lock released on exit"
exit 0
