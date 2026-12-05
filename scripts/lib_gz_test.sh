#!/usr/bin/env bash
# Shared host-side preflight + container run for the Gazebo test scripts (sourced, not run).
#   gz_test_main <name> <inside-script args...>
# Preflight: >= 1500 MB available (never skipped), no running container / GPU job (FORCE=1 skips), image present,
# the offline dry run of the same test passes. DRY=1 stops after the dry run (no Docker).
# Exit: 0 PASS, 1 FAIL, 2 error (setup), 3 preflight refused.
set -euo pipefail
gz_test_main() {
  local NAME="$1"; shift
  # GURDY4_EXTRA_FLAGS="vi_desaturate sim_dt": extra flags for THIS run (offline dry run + Gazebo), appended to the
  # script's own GURDY4_RUN_FLAGS; config/flags.yaml is never changed by a run
  export GURDY4_RUN_FLAGS="${GURDY4_RUN_FLAGS:-}${GURDY4_EXTRA_FLAGS:+ $GURDY4_EXTRA_FLAGS}"
  local MISSION="$1"
  cd "$(dirname "${BASH_SOURCE[0]}")/.."
  local REPO="$PWD" IMAGE="${IMAGE:-gurdy2/ros:jazzy}"
  local OUT="results/${NAME}/$(date -u +%Y%m%d_%H%M%S)"
  local PY="${PY:-$HOME/projects/.venv-gurdy3/bin/python}"
  [ -x "$PY" ] || PY=".venv/bin/python"
  mkdir -p "$OUT"
  log() { echo "[$NAME $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
  local AVAIL; AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
  log "RAM available: ${AVAIL} MB (need >= 1500)"
  if [ "$AVAIL" -lt 1500 ]; then log "REFUSED: under 1500 MB available"; exit 3; fi
  if [ "${DRY:-0}" != "1" ]; then
    command -v docker >/dev/null || { log "REFUSED: docker not found"; exit 3; }
    docker image inspect "$IMAGE" >/dev/null 2>&1 || { log "REFUSED: image $IMAGE missing (reuse, never rebuild)"; exit 3; }
  fi
  log "offline dry run (same scenario + grader on the numpy model)"
  if ! "$PY" scripts/mission_test.py --mission "$MISSION" --offline --out "$OUT/offline" > "$OUT/offline.log" 2>&1; then
    log "REFUSED: offline dry run failed: $OUT/offline.log"; exit 3; fi
  log "offline dry run: PASS"
  if [ "${DRY:-0}" = "1" ]; then log "DRY=1: stopping before Docker"; exit 0; fi
  # the shared GPU / Gazebo lock for the whole run (waits; refuses if the lock file is missing)
  source "$(dirname "${BASH_SOURCE[0]}")/lib_gpu_lock.sh"
  gurdy4_gpu_lock "$NAME"         # in THIS shell (not a pipeline subshell): the lock lives as long as this script
  AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
  if [ "$AVAIL" -lt 1500 ]; then log "REFUSED: under 1500 MB available after the lock"; exit 3; fi
  log "container $IMAGE: build + headless Gazebo + $MISSION (about 5-10 min)"
  set +e
  timeout --foreground "${GZ_TIMEOUT_S:-1200}" docker run --rm --init --name "gurdy4_${NAME}" --memory 5g ${GZ_DOCKER_NET:+--network "$GZ_DOCKER_NET"} ${GZ_PUBLISH:-} ${GZ_EXTRA_ARGS:-} \
    -e GURDY4_RUN_FLAGS="${GURDY4_RUN_FLAGS:-}" -e VLA_N="${VLA_N:-}" -e VLA_SEED0="${VLA_SEED0:-}" -e VLA_DEADLINE="${VLA_DEADLINE:-}" -e VLA_DISK_FILE="${VLA_DISK_FILE:-}" -e VLA_SET="${VLA_SET:-}" -e VLA_RUNS="${VLA_RUNS:-}" -e VLA_URL="${VLA_URL:-}" -e EXPECT_SHA="${EXPECT_SHA:-}" -e GURDY4_WEB_TOKEN="${GURDY4_WEB_TOKEN:-}" -e GURDY4_SPEECH_URL="${GURDY4_SPEECH_URL:-}" -e GURDY4_WEB_CAMERA="${GURDY4_WEB_CAMERA:-}" -e WEB_BUNDLE="${WEB_BUNDLE:-}" -e GURDY4_WEB_HOST_PORT="${GURDY4_WEB_HOST_PORT:-}" -e GZ_GUI="${GZ_GUI:-0}" -e GUI_VIEW="${GUI_VIEW:-follow}" -e GURDY4_HELDOUT="${GURDY4_HELDOUT:-}" -e VLN_WORLD="${VLN_WORLD:-}" -e GURDY4_VLM_BRIDGE="${GURDY4_VLM_BRIDGE:-}" -e ROS_DOMAIN_ID=45 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION="gurdy4_${NAME}" \
    -v "$REPO":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 \
    "$IMAGE" bash scripts/mission_inside.sh "$@" "$OUT" 2>&1 | tee -a "$OUT/run.log"
  local RC=${PIPESTATUS[0]}
  set -e
  [ "$RC" = "124" ] && log "TIMEOUT (${GZ_TIMEOUT_S:-1200} s)" && RC=2
  rc_word() { case $1 in 0) echo PASS;; 1) echo FAIL;; 2) echo ERROR;; 3) echo REFUSED;; *) echo "rc$1";; esac; }
  log "exit code $RC: $(rc_word "$RC")"
  [ -f "$OUT/summary.md" ] && cat "$OUT/summary.md"
  log "results: $OUT"
  exit "$RC"
}
