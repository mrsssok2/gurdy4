#!/usr/bin/env bash
# Queue for the second RL v7 laptop trial (scripts/rl_v7_trial.sh): it does not fit tonight's lock gap (the humanoid
# until ~20:45 IST, the v4 LLM queue from 21:30), so: wait for AFTER_PID (the v6 LLM queue, last of the 2026-12-03 LLM
# runs) to end, then not before START (default 2026-12-03 07:00 IST); the trial itself refuses unless it can end by
# END_UTC (default 05:30 = 11:00 IST) and waits for the lock at most until then.
#   AFTER_PID=<pid> scripts/rl_v7_trial_queue.sh <name>
cd "$(dirname "${BASH_SOURCE[0]}")/.."
NAME="${1:?name}"; START="${START:-2026-12-03T07:00:00+05:30}"; POLL_S="${POLL_S:-30}"
Q() { echo "$(date -u +%H:%M:%S) rl_v7_trial_queue: $*"; }
if [ -n "${AFTER_PID:-}" ]; then
  Q "waiting for process $AFTER_PID to end first"
  while kill -0 "$AFTER_PID" 2>/dev/null; do sleep "$POLL_S"; done
fi
s=$(date -d "$START" +%s)
Q "waiting for $START"
while [ "$(date +%s)" -lt "$s" ]; do sleep "$POLL_S"; done
END_UTC="${END_UTC:-05:30}" scripts/rl_v7_trial.sh "$NAME" 35 7; rc=$?
Q "trial finished rc=$rc"; exit $rc
