#!/usr/bin/env bash
# gurdy4's use of the SHARED machine-wide lock (sourced). The mechanism is scripts/gpu_lock.sh (identical copy of the one
# in every project, GPU_LOCK_VERSION; set up by Terminal 1, 2026-11-28): one lock ~/projects/.gpu_lock taken once per
# batch, held until the owning script exits, nested scripts of the batch do not wait (GPU_LOCK_OWNER_PID), DRY_RUN=1
# never locks. This file only names the owner "gurdy4:<what>" and stops the script if the lock is not acquired.
#   source scripts/lib_gpu_lock.sh && gurdy4_gpu_lock claw_mission_test
# Why: two gurdy4 runs launched "when docker ps was empty" ran next to Gurdy 3.0's can tries (3/3 -> 0/3).
source "$(dirname "${BASH_SOURCE[0]}")/gpu_lock.sh"

gurdy4_gpu_lock() {
  gpu_lock_acquire "gurdy4:${1:-$(basename "$0")}" "${GPU_LOCK_TIMEOUT:-0}" || { echo "[gpu_lock] REFUSED: lock not acquired"; exit 3; }
}
