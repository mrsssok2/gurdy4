#!/usr/bin/env bash
# HELD-OUT v5 (CLAUDE.md rule 1; scenarios committed 2026-11-30 BEFORE any run): 3 tries each of first_flight
# (hover 0.8 m), mode_switch_test and claw_mission_test on the heldout_v5 scenarios (GURDY4_HELDOUT=5), with the flags
# under test for this run only: GURDY4_EXTRA_FLAGS="vi_desaturate sim_dt" (palm stop is on by default). Thresholds: the
# committed dev pass blocks, unchanged. ONE lock hold for the whole batch (~/projects/.gpu_lock, blocking wait).
#   scripts/heldout_v5.sh          ->  results/heldout_v5/<UTC stamp>/summary.md
#   DRY=1 scripts/heldout_v5.sh    ->  the offline dry runs of the same scenarios only (no lock, no Gazebo, no results dir)
set -uo pipefail
cd "$(dirname "$0")/.."
export GURDY4_HELDOUT=5 GURDY4_EXTRA_FLAGS="vi_desaturate sim_dt"
TESTS="first_flight mode_switch_test claw_mission_test"
if [ "${DRY:-0}" = "1" ]; then                      # honoured BEFORE any lock / results dir
  rc=0
  for t in $TESTS; do echo "[heldout_v5] DRY=1: $t"; DRY=1 scripts/$t.sh | grep -E "offline dry run: |REFUSED" || rc=1; done
  exit $rc
fi
OUT="results/heldout_v5/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[heldout_v5 $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock heldout_v5        # held for the WHOLE batch; the test scripts inside do not wait (GPU_LOCK_OWNER_PID)
echo "| test | try | result | exit | results dir |" > "$OUT/summary.md"
echo "|---|---|---|---|---|" >> "$OUT/summary.md"
for t in $TESTS; do
  pass=0
  for n in 1 2 3; do
    log "=== $t held-out v5 try $n/3 ==="
    scripts/$t.sh > "$OUT/${t}_$n.log" 2>&1; rc=$?
    d=$(grep -o "results: results/[^ ]*" "$OUT/${t}_$n.log" | tail -1 | cut -d' ' -f2)
    case $rc in 0) r=PASS; pass=$((pass + 1));; 1) r=FAIL;; 2) r="ERROR (setup)";; 3) r=REFUSED;; *) r="exit $rc";; esac
    log "$t try $n: $r ($d)"
    echo "| $t | $n | $r | $rc | ${d:-n/a} |" >> "$OUT/summary.md"
  done
  echo "" >> "$OUT/summary.md"; echo "**$t: $pass / 3 passed**" >> "$OUT/summary.md"; echo "" >> "$OUT/summary.md"
done
cat "$OUT/summary.md"
