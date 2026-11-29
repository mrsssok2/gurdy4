#!/usr/bin/env bash
# HELD-OUT v2 claw runs (CLAUDE.md rule 1): 3 tries of claw_mission_test on the heldout_v2 scenario of
# mission_tests.yaml (box at (2.1, -1.2), home (0.5, 1.1); committed before any run), with the claw_recentre dev fix.
# Thresholds: the committed dev claw block, unchanged. One container at a time. Takes the shared GPU lock
# ~/projects/.gpu_lock (scripts/gpu_lock.sh) for the whole batch and waits on it: append it to the overnight queue.
#   scripts/heldout_claw_v2.sh     ->  results/heldout_v2/<UTC stamp>/summary.md
#   DRY=1 scripts/heldout_claw_v2.sh  ->  the offline dry run of the same scenario only (no lock, no Gazebo, no results dir)
set -uo pipefail
cd "$(dirname "$0")/.."
# DRY=1 used to be IGNORED here: on 2026-11-29 a dry-run loop queued a REAL 3-try held-out run on the GPU lock (stopped
# while still waiting). Now it is honoured BEFORE any lock / results dir: scenario and thresholds unchanged.
if [ "${DRY:-0}" = "1" ]; then
  echo "[heldout_v2 $(date +%H:%M:%S)] DRY=1: offline dry run of the held-out v2 scenario only (no lock, no Gazebo)"
  GURDY4_HELDOUT=2 DRY=1 exec scripts/claw_mission_test.sh
fi
OUT="results/heldout_v2/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[heldout_v2 $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock heldout_claw_v2   # waits on ~/projects/.gpu_lock, held for all 3 tries (GPU_LOCK_TIMEOUT = optional limit, s)
echo "| try | result | exit | results dir |" > "$OUT/summary.md"
echo "|---|---|---|---|" >> "$OUT/summary.md"
pass=0
for n in 1 2 3; do
  log "=== claw held-out v2 try $n/3 ==="
  GURDY4_HELDOUT=2 scripts/claw_mission_test.sh > "$OUT/claw_$n.log" 2>&1; rc=$?
  d=$(grep -o "results: results/[^ ]*" "$OUT/claw_$n.log" | tail -1 | cut -d' ' -f2)
  case $rc in 0) r=PASS; pass=$((pass + 1));; 1) r=FAIL;; 2) r="ERROR (setup)";; 3) r=REFUSED;; *) r="exit $rc";; esac
  log "try $n: $r ($d)"
  echo "| $n | $r | $rc | ${d:-n/a} |" >> "$OUT/summary.md"
  if [ -n "$(docker ps -q --filter name=gurdy4_)" ]; then docker stop $(docker ps -q --filter name=gurdy4_) > /dev/null; fi
done
echo "" >> "$OUT/summary.md"; echo "**$pass / 3 passed**" >> "$OUT/summary.md"
cat "$OUT/summary.md"
log "docker ps: $(docker ps --format '{{.Names}}' | tr '\n' ' ')"
