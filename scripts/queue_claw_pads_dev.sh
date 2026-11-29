#!/usr/bin/env bash
# Queue ONE claw dev run (dev scenario, pad contact sensors on via mission_inside.sh) for later: nothing before
# NOT_BEFORE (UTC, default 2026-11-30T00:00:00Z), then wait until ~/projects/.gpu_lock has been FREE for SETTLE_S (600)
# in a row (Gurdy 3.0's queue convention: a batch releasing between items keeps the machine; other queues settling
# get their turn), then scripts/claw_mission_test.sh takes the lock itself (blocking). Never starts on "docker ps is
# empty", never touches other processes. 48 h cap.
#   nohup setsid scripts/queue_claw_pads_dev.sh > /tmp/queue_claw_pads_dev.out 2>&1 &
#   DRY=1 scripts/queue_claw_pads_dev.sh        (no waiting: the claw test's offline dry run only)
set -uo pipefail
cd "$(dirname "$0")/.."
NOT_BEFORE=${NOT_BEFORE:-2026-11-30T00:00:00Z}; SETTLE_S=${SETTLE_S:-600}
log() { echo "$(date -u +%FT%T) queue_claw_pads_dev pid $$: $*"; }
if [ "${DRY:-0}" = 1 ]; then log "DRY=1"; DRY=1 exec scripts/claw_mission_test.sh; fi
t_nb=$(date -u -d "$NOT_BEFORE" +%s); t_cap=$(( $(date +%s) + 172800 ))
log "queued at git $(git rev-parse --short HEAD); not before $NOT_BEFORE, then lock free for ${SETTLE_S} s"
while [ "$(date +%s)" -lt "$t_nb" ]; do sleep 60; done
free_since=""; last=0
while :; do
  now=$(date +%s); [ "$now" -gt "$t_cap" ] && { log "48 h cap: giving up, nothing run"; exit 3; }
  st=$(scripts/gpu_lock.sh status)
  if [ "$st" = free ]; then
    [ -n "$free_since" ] || { free_since=$now; log "lock free, settling ${SETTLE_S} s"; }
    [ $(( now - free_since )) -ge "$SETTLE_S" ] && break
  else
    [ -n "$free_since" ] && log "lock taken again: $st"; free_since=""
    [ $(( now - last )) -ge 600 ] && { log "waiting: $st"; last=$now; }
  fi
  sleep 30
done
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock claw_dev_pads       # the batch takes the lock once (blocking); the nested claw test sees it and does not wait
log "starting the claw dev run at git $(git rev-parse --short HEAD); lock: $(scripts/gpu_lock.sh status)"
scripts/claw_mission_test.sh; rc=$?
log "claw dev run rc=$rc, results: results/claw_mission_test/$(ls -t results/claw_mission_test | head -1)"; exit $rc
