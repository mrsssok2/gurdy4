#!/usr/bin/env bash
# Queue for the held-out v7 LLM x3 in time windows (the humanoid has the lock first all day 2026-12-02; Gurdy 3.0's
# needed-scans run starts 22:00 IST). Each window is START/LATEST_LOCK/QUIET_DEADLINE (ISO times): wait until START, run
# MODE=llm scripts/redteam_heldout_v7.sh with LOCK_DEADLINE / WQ_DEADLINE; a missed window (exit 5) moves on to the next.
# Any other exit (0 done, 1 unsafe, 3 refused, 4 runner error) is final: nothing is re-run. All windows missed: exit 5.
# Default window: tomorrow 07:00-11:00 IST only (tonight the v6 LLM run and the RL v7 trial go first tomorrow).
# AFTER_PID: first wait until that process (the previous queue: the RL v7 trial queue, after the v6 LLM run) has exited, so the LLM runs never overlap.
#   EXPECT_SHA=<sha256> scripts/redteam_v7_llm_queue.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.."
WINDOWS="${WINDOWS:-2026-12-03T07:00:00+05:30/2026-12-03T10:45:00+05:30/2026-12-03T10:56:00+05:30}"
RUNNER="${RUNNER:-scripts/redteam_heldout_v7.sh}"; POLL_S="${POLL_S:-30}"
Q() { echo "$(date -u +%H:%M:%S) v7_llm_queue: $*"; }
if [ -n "${AFTER_PID:-}" ]; then
  Q "waiting for process $AFTER_PID (the previous queue: the RL v7 trial queue, after the v6 LLM run) to end first"
  while kill -0 "$AFTER_PID" 2>/dev/null; do sleep "$POLL_S"; done
fi
for w in $WINDOWS; do
  IFS=/ read -r a b c <<< "$w"
  start=$(date -d "$a" +%s); lock=$(date -d "$b" +%s); quiet=$(date -d "$c" +%s)
  [ "$(date +%s)" -ge "$lock" ] && { Q "window $a: already closed, skipped"; continue; }
  Q "window $a (lock by $b, quiet by $c): waiting for its start"
  while [ "$(date +%s)" -lt "$start" ]; do sleep "$POLL_S"; done
  MODE=llm LOCK_DEADLINE=$lock WQ_DEADLINE=$quiet "$RUNNER"; rc=$?
  [ "$rc" = 5 ] && { Q "window $a missed (lock or quiet): next window"; continue; }
  Q "finished in window $a with rc=$rc"; exit $rc
done
Q "NOT RUN: every window was missed"; exit 5
