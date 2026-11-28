#!/usr/bin/env bash
# Shared GPU / Gazebo lock (sourced). Every gurdy4 script that starts Gazebo or uses the GPU takes the machine-wide flock
# ~/projects/.gpu_lock (set up by the cross-project convention: Terminal 1, 2026-11-28) for its WHOLE run and waits on
# it. Why: two gurdy4 dev runs launched "when docker ps was empty" started in the gaps between Gurdy 3.0's per-try
# stacks and ran next to its can tries (its results dropped 3/3 -> 0/3).
#   gpu_lock_acquire      blocks until the lock is ours (GPU_LOCK_WAIT_MIN = optional limit, minutes)
# The lock is held by fd 9 until this shell exits. Batch wrappers take it once; child scripts see GPU_LOCK_HELD=1 and
# do not lock again (a second flock on the same file from a child would deadlock).
# Missing lock file -> refuse (exit 3): never run uncoordinated. GPU_LOCK_FILE overrides the path (tests).
gpu_lock_acquire() {
  if [ "${GPU_LOCK_HELD:-}" = "1" ]; then
    echo "[gpu_lock] held by the parent batch"
    return 0
  fi
  local f="${GPU_LOCK_FILE:-$HOME/projects/.gpu_lock}"
  if [ ! -e "$f" ]; then
    echo "[gpu_lock] REFUSED: shared lock $f does not exist (no uncoordinated Gazebo / GPU runs)"
    exit 3
  fi
  exec 9<>"$f"
  echo "[gpu_lock] waiting for $f ($(date +%H:%M:%S))"
  local wait_s="${GPU_LOCK_WAIT_S:-}"
  [ -z "$wait_s" ] && [ -n "${GPU_LOCK_WAIT_MIN:-}" ] && wait_s=$((60 * GPU_LOCK_WAIT_MIN))
  if [ -n "$wait_s" ]; then
    flock -w "$wait_s" 9 || { echo "[gpu_lock] REFUSED: not acquired in ${wait_s} s"; exit 3; }
  else
    flock 9
  fi
  export GPU_LOCK_HELD=1
  echo "[gpu_lock] acquired ($(date +%H:%M:%S))"
  # with the lock held, nothing else should be running; a leftover foreign container -> wait, then refuse (never run beside it)
  local t0
  t0=$(date +%s)
  while [ -n "$(docker ps --format '{{.Names}}' 2>/dev/null | grep -v '^gurdy4_')" ]; do
    if [ $(( $(date +%s) - t0 )) -gt "${GPU_LOCK_FOREIGN_WAIT_S:-600}" ]; then
      echo "[gpu_lock] REFUSED: containers still running under the lock:"; docker ps --format '{{.Names}}'
      exit 3
    fi
    sleep 10
  done
}
