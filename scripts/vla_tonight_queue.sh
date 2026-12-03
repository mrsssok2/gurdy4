#!/usr/bin/env bash
# Grasp VLA demos tonight (user 2026-12-03): wait for AFTER_PIDS (Gurdy 3.0's VLA held-out queue), then under the GPU lock
#   1. dev check: VLA_N=10 VLA_SEED0=0 scripts/vla_record_gazebo.sh   (its smoke verdict must PASS)
#   2. only then: VLA_N=300 VLA_SEED0=1000 (no episode starts unless it can end before DEADLINE)
#   3. scripts/vla_vast.sh pack <the 300-run episodes>   -> ~/vast_upload/vla_grasp_v1/ + sha256
# Everything must end by DEADLINE (default 2026-12-04 08:30 IST). Summary: results/vla_demos/tonight_<stamp>.txt
# Disk guard (user 2026-12-03, Windows C: holds WSL's disk): a host watcher writes C: free bytes every WATCH_S s to
# results/vla_demos/c_free.txt (the container reads it: VLA_DISK_FILE); no episode starts below 3 GB (what exists is kept);
# the pack is SKIPPED if C: free < data size + 2 GB. VLA_TEST_C_FREE / RECORDER: test stubs only.
#   AFTER_PIDS="253615 266153" nohup scripts/vla_tonight_queue.sh > /tmp/vla_tonight.out 2>&1 &
set -uo pipefail
cd "$(dirname "$0")/.."
DL=$(date -d "${DEADLINE:-2026-12-04T08:30:00+05:30}" +%s)
SUM="results/vla_demos/tonight_$(date -u +%Y%m%d_%H%M%S).txt"; mkdir -p results/vla_demos
Q() { echo "$(date -u +%H:%M:%S) vla_tonight: $*" | tee -a "$SUM"; }
for p in ${AFTER_PIDS:-}; do Q "waiting for process $p (Gurdy 3.0) to end"; while kill -0 "$p" 2>/dev/null; do sleep 30; done; done
left() { echo $(( DL - $(date +%s) )); }
c_free() { if [ -n "${VLA_TEST_C_FREE:-}" ]; then echo "$VLA_TEST_C_FREE"; else df -B1 --output=avail /mnt/c | tail -1 | tr -d ' '; fi; }
export VLA_DISK_FILE=results/vla_demos/c_free.txt
( while true; do echo "$(c_free) $(date +%s)" > "$VLA_DISK_FILE.tmp" && mv "$VLA_DISK_FILE.tmp" "$VLA_DISK_FILE"; sleep "${WATCH_S:-20}"; done ) &
WATCH=$!; trap 'kill "$WATCH" 2>/dev/null' EXIT
sleep 1
Q "C: free $(( $(c_free) / 1000000000 )) GB at start"
run() {   # N SEED0 -> rc; the lock wait and the container both end before the deadline
  local t; t=$(left); [ "$t" -gt 900 ] || { Q "NOT RUN: less than 15 min before the deadline"; return 5; }
  VLA_N=$1 VLA_SEED0=$2 VLA_DEADLINE=$DL GZ_TIMEOUT_S=$(( t - 300 )) GPU_LOCK_TIMEOUT=$(( t - 900 )) "${RECORDER:-scripts/vla_record_gazebo.sh}"
}
run 10 0; rc=$?
DEV=$(ls -td results/vla_demos/2*/ | head -1)
Q "1. dev check (10 episodes): rc=$rc ($DEV) $(cat "$DEV/summary.json" 2>/dev/null | python3 -c 'import json,sys; d=json.load(sys.stdin)["diag"]; print("smoke", json.dumps(d["smoke"]))' 2>/dev/null)"
[ "$rc" = 0 ] || { Q "STOP: the dev check did not pass; the 300-demo run is NOT RUN"; exit "$rc"; }
run 300 1000; rc=$?
FULL=$(ls -td results/vla_demos/2*/ | head -1)
Q "2. demos (300 planned): rc=$rc ($FULL) $(cat "$FULL/summary.json" 2>/dev/null | python3 -c 'import json,sys; d=json.load(sys.stdin)["diag"]; o=d["outcomes"]; print(len(o), "recorded,", o.count("success"), "successes,", o.count("error"), "errors, stopped by deadline:", d["stopped_by_deadline"], ", stopped by disk:", d.get("stopped_by_disk"))' 2>/dev/null)"
[ -d "$FULL/episodes" ] || { Q "STOP: no episodes: no pack"; exit 1; }
DATA=$(du -sb "$FULL/episodes" | cut -f1); FREE=$(c_free); NEED=$(( DATA + 2000000000 ))
if [ "$FREE" -lt "$NEED" ]; then
  Q "3. pack SKIPPED: C: free $(( FREE / 1000000 )) MB < data $(( DATA / 1000000 )) MB + 2000 MB (episodes kept in $FULL/episodes)"; exit 6
fi
scripts/vla_vast.sh pack "$FULL/episodes" 2>&1 | tail -2 | tee -a "$SUM"
Q "3. pack: $(cat ~/vast_upload/vla_grasp_v1/vla_grasp_v1_upload.tar.sha256 2>/dev/null || echo 'FAILED') selection: $(cat ~/vast_upload/vla_grasp_v1/vla_grasp_v1_selection.json 2>/dev/null | tr -d '\n ' | cut -c1-200)"
