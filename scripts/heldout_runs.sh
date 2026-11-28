#!/usr/bin/env bash
# HELD-OUT Gazebo runs (CLAUDE.md rule 1): 3 runs each of claw_mission_test, first_flight, mode_switch_test, one
# container at a time. claw / mode_switch use the held-out scenarios of mission_tests.yaml (GURDY4_HELDOUT=1; committed
# before any run); first_flight repeats its committed test (its scenario was never tuned on). Thresholds: the committed
# pass blocks, unchanged. Summary: results/heldout/<UTC stamp>/summary.md.
set -uo pipefail
cd "$(dirname "$0")/.."
OUT="results/heldout/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[heldout $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock heldout_runs      # held for the WHOLE batch; the test scripts inside do not wait (GPU_LOCK_OWNER_PID)
echo "| test | run | result | exit | results dir |" > "$OUT/table.md"
echo "|---|---|---|---|---|" >> "$OUT/table.md"
for t in claw_mission_test first_flight mode_switch_test; do
  for n in 1 2 3; do
    log "=== $t run $n/3 ==="
    if [ "$t" = "first_flight" ]; then
      scripts/$t.sh > "$OUT/${t}_$n.log" 2>&1; rc=$?
    else
      GURDY4_HELDOUT=1 scripts/$t.sh > "$OUT/${t}_$n.log" 2>&1; rc=$?
    fi
    d=$(grep -o "results: results/[^ ]*" "$OUT/${t}_$n.log" | tail -1 | cut -d' ' -f2)
    case $rc in 0) r=PASS;; 1) r=FAIL;; 2) r="ERROR (setup)";; 3) r="REFUSED";; *) r="exit $rc";; esac
    log "$t run $n: $r ($d)"
    echo "| $t | $n | $r | $rc | ${d:-n/a} |" >> "$OUT/table.md"
    if [ -n "$(docker ps -q --filter name=gurdy4_)" ]; then docker stop $(docker ps -q --filter name=gurdy4_) > /dev/null; fi
  done
done
cp "$OUT/table.md" "$OUT/summary.md"
cat "$OUT/summary.md"
log "docker ps: $(docker ps --format '{{.Names}}' | tr '\n' ' ')"
