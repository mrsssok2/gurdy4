#!/usr/bin/env bash
# Quiet-machine gate for batches (sourced or run): returns once, for QUIET_S seconds in a row (default 600),
#   * the shared GPU lock is free (scripts/gpu_lock.sh status),
#   * no gurdy3_* container runs,
#   * at least MIN_RAM_MB (default 3000) of RAM is available,
#   * the 1-min load average is at most MAX_LOAD (default 3.0 on 12 CPUs): no CPU-heavy job of another project.
# The RAM condition (INC-2026-12-01-01): another project's CPU-only test run (5.4 GB RSS, no lock) left 1494 MB, and the
# Gazebo preflight (>= 1500 MB) refused the VLN dev run right after the gate said "quiet". The gate never kills or waits
# on anything else; the caller still takes the lock (lib_gpu_lock.sh) for the whole batch.
# WQ_DEADLINE=<epoch>: exit 5 if the quiet period has not completed by then (a time-boxed window).
# WQ_HOLDING_LOCK=1: the caller took the lock FIRST (so a queue that polls and locks at once cannot win the settle
# window, 2026-12-01 starvation); the lock condition is then "held by this caller" (GPU_LOCK_OWNER_PID) instead of free.
#   scripts/wait_quiet.sh   |   QUIET_S=0 scripts/wait_quiet.sh (one check)
cd "$(dirname "${BASH_SOURCE[0]}")/.."
QUIET_S="${QUIET_S:-600}"; MIN_RAM_MB="${MIN_RAM_MB:-3000}"; MAX_LOAD="${MAX_LOAD:-3.0}"   # 1-min load average (12 CPUs)
wq_log() { echo "$(date -u +%H:%M:%S) wait_quiet: $*"; }
since=""
while true; do
  if [ -n "${WQ_DEADLINE:-}" ] && [ "$(date +%s)" -ge "$WQ_DEADLINE" ]; then    # epoch: give up (caller decides)
    wq_log "deadline $(date -u -d @"$WQ_DEADLINE" +%H:%M:%SZ) passed before $QUIET_S s of quiet: giving up"; exit 5
  fi
  st=$(scripts/gpu_lock.sh status 2>&1 | head -1)
  g3=$(docker ps --format '{{.Names}}' 2>/dev/null | grep -c '^gurdy3' || true)
  ram=$(free -m | awk '/^Mem:/ {print $7}')
  load=$(cut -d' ' -f1 /proc/loadavg)
  calm=$(awk -v l="$load" -v m="$MAX_LOAD" 'BEGIN {print (l <= m) ? 1 : 0}')
  if [ "${WQ_HOLDING_LOCK:-0}" = 1 ]; then          # the caller already holds the lock: it must be OURS
    case "$st" in "held by gurdy4:"*"(pid ${GPU_LOCK_OWNER_PID:-none},"*) lk=ok ;; *) lk=no ;; esac
  else lk=$([ "$st" = "free" ] && echo ok || echo no); fi
  if [ "$lk" = ok ] && [ "$g3" = "0" ] && [ "$ram" -ge "$MIN_RAM_MB" ] && [ "$calm" = 1 ]; then
    [ -z "$since" ] && since=$(date +%s) && wq_log "quiet (RAM avail $ram MB): settling $QUIET_S s"
    [ $(( $(date +%s) - since )) -ge "$QUIET_S" ] && { wq_log "quiet for $QUIET_S s"; break; }
  else
    [ -n "$since" ] && wq_log "busy: lock '$st', gurdy3 containers $g3, RAM avail $ram MB (need $MIN_RAM_MB), load $load (max $MAX_LOAD)"
    since=""
  fi
  sleep 30
done
