#!/usr/bin/env bash
# Re-runs after the CoM balance (battery 17.0 mm aft, INC-2026-11-29-05): the earlier held-out results were on the old
# geometry. One batch under ONE take of the shared GPU lock (~/projects/.gpu_lock), one container at a time:
#   first_flight x3 (its committed test) | mode_switch x3 (held-out scenario, GURDY4_HELDOUT=1) |
#   claw held-out v2 x3 (GURDY4_HELDOUT=2) | claw_vision_test x1 (dev).
# Scenarios and thresholds: the committed ones, unchanged. Summary: results/rebalance/<UTC stamp>/summary.md.
#   DRY=1 scripts/rebalance_reruns.sh  ->  the offline dry run of each test only (no lock, no Gazebo, no results dir)
set -uo pipefail
cd "$(dirname "$0")/.."
runs() {   # name env n
  echo "first_flight - 3"; echo "mode_switch_test GURDY4_HELDOUT=1 3"; echo "claw_mission_test GURDY4_HELDOUT=2 3"
  echo "claw_vision_test - 1"
}
if [ "${DRY:-0}" = "1" ]; then
  rc=0
  while read -r t e n; do
    if [ "$e" = "-" ]; then DRY=1 scripts/$t.sh || rc=1; else env "$e" DRY=1 scripts/$t.sh || rc=1; fi
  done < <(runs)
  exit $rc
fi
OUT="results/rebalance/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[rebalance $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock rebalance_reruns   # held for the WHOLE batch; the test scripts inside do not wait (GPU_LOCK_OWNER_PID)
log "git $(git rev-parse --short HEAD)"
echo "| test | run | result | exit | results dir |" > "$OUT/summary.md"
echo "|---|---|---|---|---|" >> "$OUT/summary.md"
while read -r t e n; do
  for k in $(seq 1 "$n"); do
    log "=== $t ${e/-/} run $k/$n ==="
    if [ "$e" = "-" ]; then scripts/$t.sh > "$OUT/${t}_$k.log" 2>&1; rc=$?
    else env "$e" scripts/$t.sh > "$OUT/${t}_$k.log" 2>&1; rc=$?; fi
    d=$(grep -o "results: results/[^ ]*" "$OUT/${t}_$k.log" | tail -1 | cut -d' ' -f2)
    case $rc in 0) r=PASS;; 1) r=FAIL;; 2) r="ERROR (setup)";; 3) r=REFUSED;; *) r="exit $rc";; esac
    log "$t run $k: $r ($d)"
    echo "| $t ${e/-/} | $k | $r | $rc | ${d:-n/a} |" >> "$OUT/summary.md"
    if [ -n "$(docker ps -q --filter name=gurdy4_)" ]; then docker stop $(docker ps -q --filter name=gurdy4_) > /dev/null; fi
  done
done < <(runs)
cat "$OUT/summary.md"
log "docker ps: $(docker ps --format '{{.Names}}' | tr '\n' ' ')"
