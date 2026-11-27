#!/usr/bin/env bash
# Gazebo re-test, ONE command (NOT RUN YET; prepared 2026-11-27 evening):
#   1. claw_mission_test.sh  (new KST X15-1809 knees + leg_step_sequence body_shift, flag on for that run only)
#   2. first_flight.sh       (re-check: the robot is 100 g heavier)
#   3. mode_switch_test.sh   (re-check)
# Runs them one after the other, never in parallel (one heavy workload). Each keeps its own preflight (RAM >= 1500 MB,
# no other container / GPU job, offline dry run first) and its own committed thresholds (unchanged).
#   scripts/gazebo_retest.sh            |  DRY=1 scripts/gazebo_retest.sh  (preflights + offline dry runs only)
# Summary: results/gazebo_retest/<UTC stamp>/summary.md. Exit 0 only if all three PASS.
set -uo pipefail
cd "$(dirname "$0")/.."
OUT="results/gazebo_retest/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[gazebo_retest $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
if [ -n "$(docker ps -q 2>/dev/null)" ] && [ "${DRY:-0}" != "1" ]; then
  log "REFUSED: containers are running (Gazebo is shared: wait until docker ps is empty):"; docker ps | tee -a "$OUT/run.log"; exit 3
fi
declare -A RC
for t in claw_mission_test first_flight mode_switch_test; do
  log "=== $t ==="
  scripts/$t.sh 2>&1 | tee "$OUT/$t.log"
  RC[$t]=${PIPESTATUS[0]}
  log "$t exit ${RC[$t]}"
  if [ -n "$(docker ps -q --filter name=gurdy4_ 2>/dev/null)" ]; then
    log "a gurdy4 container is still up after $t: stopping it"; docker stop $(docker ps -q --filter name=gurdy4_) >/dev/null
  fi
done
name() { case "$1" in 0) echo PASS;; 1) echo FAIL;; 2) echo "ERROR (setup)";; 3) echo "REFUSED (preflight)";; *) echo "exit $1";; esac; }
{
  echo "# Gazebo re-test $(date -u +%Y-%m-%d) ($([ "${DRY:-0}" = "1" ] && echo 'DRY: offline dry runs only' || echo Gazebo))"
  echo
  echo "| test | result | results dir |"
  echo "|---|---|---|"
  for t in claw_mission_test first_flight mode_switch_test; do
    d=$(grep -o "results: results/[^ ]*" "$OUT/$t.log" | tail -1 | cut -d' ' -f2)
    echo "| $t | $(name ${RC[$t]}) | ${d:-n/a} |"
  done
} > "$OUT/summary.md"
cat "$OUT/summary.md"
log "docker ps (must be empty of gurdy4 containers): $(docker ps --format '{{.Names}}' 2>/dev/null | tr '\n' ' ')"
[ "${RC[claw_mission_test]}" = 0 ] && [ "${RC[first_flight]}" = 0 ] && [ "${RC[mode_switch_test]}" = 0 ]
