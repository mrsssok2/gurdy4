#!/usr/bin/env bash
# HELD-OUT v2 claw runs (CLAUDE.md rule 1): 3 tries of claw_mission_test on the heldout_v2 scenario of
# mission_tests.yaml (box at (2.1, -1.2), home (0.5, 1.1); committed before any run), with the claw_recentre dev fix.
# Thresholds: the committed dev claw block, unchanged. One container at a time; waits (up to WAIT_MIN, default 120 min)
# until docker ps is empty and no GPU compute job is running, so it can be appended after other overnight blocks.
#   scripts/heldout_claw_v2.sh     ->  results/heldout_v2/<UTC stamp>/summary.md
set -uo pipefail
cd "$(dirname "$0")/.."
OUT="results/heldout_v2/$(date -u +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
log() { echo "[heldout_v2 $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
deadline=$(( $(date +%s) + 60 * ${WAIT_MIN:-120} ))
until [ -z "$(docker ps -q)" ] && [ -z "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader 2>/dev/null)" ]; do
  [ "$(date +%s)" -lt "$deadline" ] || { log "REFUSED: machine still busy after ${WAIT_MIN:-120} min"; exit 3; }
  sleep 30
done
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
