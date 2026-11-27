#!/usr/bin/env bash
# Gurdy 4.0 first flight, ONE command (host side):
#   preflight (RAM, nothing else heavy running, image present, offline dry run)
#   -> container: colcon build -> headless Gazebo (empty world, rigid land-pose legs) -> spawn
#   -> scripts/first_flight.py: arm -> climb 1 m -> hover 10 s -> land -> disarm -> PASS / FAIL + log
#
#   scripts/first_flight.sh            # the run
#   FORCE=1 scripts/first_flight.sh    # skip the "something else is running" checks (NOT the RAM check)
#   DRY=1 scripts/first_flight.sh      # preflight + offline dry run only (no Docker)
#
# Results: results/first_flight/<UTC stamp>/ (flight_log.csv, summary.md, summary.json, launch.log, build.log)
# Exit: 0 PASS, 1 FAIL, 2 error (no hover: build / spawn / bridge problem), 3 preflight refused.
# Runbook + thresholds: docs/first_flight_runbook.md, ros2_ws/src/gurdy4_flight/config/first_flight.yaml.
set -euo pipefail
cd "$(dirname "$0")/.."
REPO="$PWD"
IMAGE="${IMAGE:-gurdy2/ros:jazzy}"
STAMP="$(date -u +%Y%m%d_%H%M%S)"
OUT="results/first_flight/$STAMP"
PY="${PY:-$HOME/projects/.venv-gurdy3/bin/python}"
[ -x "$PY" ] || PY=".venv/bin/python"
mkdir -p "$OUT"
log() { echo "[first_flight $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }

# ------------------------------------------------------------------ preflight
AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
log "RAM available: ${AVAIL} MB (need >= 1500)"
if [ "$AVAIL" -lt 1500 ]; then
  log "REFUSED: under 1500 MB available. Close something (another sim / training / Ollama) and retry."; exit 3
fi
if [ "${DRY:-0}" != "1" ]; then
  if ! command -v docker >/dev/null; then log "REFUSED: docker not found"; exit 3; fi
  RUNNING=$(docker ps --format '{{.Names}} ({{.Image}})' || true)
  if [ -n "$RUNNING" ] && [ "${FORCE:-0}" != "1" ]; then
    log "REFUSED: containers are running (one heavy workload at a time, CLAUDE.md rule 3):"; echo "$RUNNING" | tee -a "$OUT/run.log"
    log "stop them, or FORCE=1 if they are idle"; exit 3
  fi
  if command -v nvidia-smi >/dev/null; then
    GPU=$(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader 2>/dev/null || true)
    if [ -n "$GPU" ] && [ "${FORCE:-0}" != "1" ]; then
      log "REFUSED: a GPU job is running (YOLO training? Ollama?):"; echo "$GPU" | tee -a "$OUT/run.log"; exit 3
    fi
  fi
  if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then log "REFUSED: image $IMAGE not found (reuse the Gurdy images; do not rebuild)"; exit 3; fi
fi

log "offline dry run (same mission code on the numpy model)"
if ! "$PY" scripts/first_flight.py --offline --enable-flight --out "$OUT/offline" > "$OUT/offline.log" 2>&1; then
  log "REFUSED: the offline dry run failed: see $OUT/offline.log"; exit 3
fi
log "offline dry run: PASS"
if [ "${DRY:-0}" = "1" ]; then log "DRY=1: stopping before Docker"; exit 0; fi

# ------------------------------------------------------------------ Gazebo run (container, headless, CPU)
log "container $IMAGE: build + headless Gazebo + first flight (about 3-6 min, the first build is the slow part)"
set +e
timeout --foreground 900 docker run --rm --init --name gurdy4_first_flight \
  --memory 5g \
  -e ROS_DOMAIN_ID=44 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=gurdy4_ff \
  -v "$REPO":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 \
  "$IMAGE" bash scripts/first_flight_inside.sh "$OUT" 2>&1 | tee -a "$OUT/run.log"
RC=${PIPESTATUS[0]}
set -e
[ "$RC" = "124" ] && log "TIMEOUT: the container ran over 15 min" && RC=2
log "exit code $RC (0 PASS, 1 FAIL, 2 error)"
[ -f "$OUT/summary.md" ] && cat "$OUT/summary.md"
log "results: $OUT"
exit "$RC"
