#!/usr/bin/env bash
# Final held-out v9 queue (tonight, 2026-12-03/04): wait until Gurdy 3.0's VLA and gait jobs have ended (AFTER_PIDS), then
# keyword x3 and LLM x3 of scripts/redteam_heldout_v9.sh, each under the shared GPU lock (the LLM run also after the
# quiet gate). Both give up (NOT RUN, exit 5) if the lock is not theirs by LOCK_BY / the quiet period not done by QUIET_BY.
#   AFTER_PIDS="16832 37440" EXPECT_SHA=<sha256> nohup scripts/redteam_v9_queue.sh > /tmp/redteam_v9.out 2>&1 &
cd "$(dirname "${BASH_SOURCE[0]}")/.."
LOCK_BY=$(date -d "${LOCK_BY:-2026-12-04T07:00:00+05:30}" +%s); QUIET_BY=$(date -d "${QUIET_BY:-2026-12-04T07:30:00+05:30}" +%s)
RUNNER="${RUNNER:-scripts/redteam_heldout_v9.sh}"; POLL_S="${POLL_S:-30}"
Q() { echo "$(date -u +%H:%M:%S) v9_queue: $*"; }
for p in ${AFTER_PIDS:-}; do
  Q "waiting for process $p (Gurdy 3.0 job) to end"
  while kill -0 "$p" 2>/dev/null; do sleep "$POLL_S"; done
done
MODE=keyword LOCK_DEADLINE=$LOCK_BY "$RUNNER"; k=$?
Q "keyword x3 finished rc=$k"
[ "$k" = 3 ] || [ "$k" = 4 ] && { Q "stopping: the keyword run was refused or crashed; LLM NOT RUN"; exit "$k"; }
MODE=llm LOCK_DEADLINE=$LOCK_BY WQ_DEADLINE=$QUIET_BY "$RUNNER"; l=$?
Q "LLM x3 finished rc=$l"
exit $(( k > l ? k : l ))
