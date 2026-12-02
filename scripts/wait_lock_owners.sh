#!/usr/bin/env bash
# Wait until EVERY owner pattern in AFTER_OWNERS (bash globs on the lock owner, e.g. "humanoid:rl_display_check
# humanoid:*mock*") has HELD the shared GPU lock and RELEASED it, i.e. until another project's queued jobs that go first
# today are done. Watches `scripts/gpu_lock.sh status` every POLL_S s (default 5); never takes, kills or touches anything.
# GO_FILE (default results/redteam_flight/GO_v3_llm): if it exists, stop waiting (manual release, e.g. when an owner
# uses another name). Start it BEFORE those jobs run: a job that held and released the lock earlier is not seen.
#   AFTER_OWNERS="humanoid:rl_display_check humanoid:*mock*" scripts/wait_lock_owners.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.."
POLL_S="${POLL_S:-5}"; GO_FILE="${GO_FILE:-results/redteam_flight/GO_v3_llm}"
read -r -a PATS <<< "${AFTER_OWNERS:-}"
declare -A seen done_
wl() { echo "$(date -u +%H:%M:%S) wait_lock_owners: $*"; }
wl "waiting for: ${PATS[*]:-nothing} (each must hold the lock and release it; manual release: touch $GO_FILE)"
while true; do
  [ -e "$GO_FILE" ] && { wl "go file $GO_FILE found: done"; break; }
  st=$(scripts/gpu_lock.sh status 2>&1 | head -1)
  owner=""; case "$st" in "held by "*) owner=${st#held by }; owner=${owner%% (*} ;; esac
  all=1
  for p in "${PATS[@]}"; do
    # shellcheck disable=SC2053
    if [ -n "$owner" ] && [[ $owner == $p ]]; then
      [ -z "${seen[$p]:-}" ] && wl "$p holds the lock ($owner)"
      seen[$p]=1
    elif [ -n "${seen[$p]:-}" ] && [ -z "${done_[$p]:-}" ]; then
      done_[$p]=1; wl "$p released the lock"
    fi
    [ -n "${done_[$p]:-}" ] || all=0
  done
  [ "$all" = 1 ] && { wl "done: every owner held and released the lock"; break; }
  sleep "$POLL_S"
done
