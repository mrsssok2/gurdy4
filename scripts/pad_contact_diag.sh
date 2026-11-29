#!/usr/bin/env bash
# Finger pad contact sensor diagnostic (INC-2026-11-29-10; ~2 min, under ~/projects/.gpu_lock, waits on it): converts the
# Gazebo robot description to SDF (finger collision names + contact sensors), starts headless Gazebo with
# pad_contacts:=true, spawns the 80 g box under the standing claw, closes the claw, and records what Gazebo and the
# bridge publish. Not a mission, nothing graded. Results: results/pad_contact_diag/<stamp>/
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="results/pad_contact_diag/$(date -u +%Y%m%d_%H%M%S)"; mkdir -p "$OUT"
IMAGE="${IMAGE:-gurdy2/ros:jazzy}"
log() { echo "[pad_contact_diag $(date +%H:%M:%S)] $*" | tee -a "$OUT/run.log"; }
AVAIL=$(free -m | awk '/^Mem:/ {print $7}'); log "RAM available: ${AVAIL} MB (need >= 1500)"
[ "$AVAIL" -ge 1500 ] || { log "REFUSED"; exit 3; }
[ "${DRY:-0}" = 1 ] && { log "DRY=1: stopping before the lock / Docker"; exit 0; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock pad_contact_diag
set +e
timeout --foreground 600 docker run --rm --init --name gurdy4_pad_contact_diag --memory 5g \
  -e ROS_DOMAIN_ID=46 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=gurdy4_pad_contact_diag \
  -v "$PWD":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 "$IMAGE" bash scripts/pad_contact_diag_inside.sh "$OUT" 2>&1 | tee -a "$OUT/run.log"
RC=${PIPESTATUS[0]}; set -e
log "exit code $RC; results: $OUT"; exit "$RC"
