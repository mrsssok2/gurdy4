#!/usr/bin/env bash
# Red-team held-out v3 (independent author, committed 2fe9b35 before any run): x3, totals only (never the cases); full
# reports stay in results/redteam_flight/heldout_v3_*. All ten brain fix flags on (B6 + v2 root-cause fixes).
#   MODE=keyword scripts/redteam_heldout_v3.sh   # keyword parsing x3: CPU only, no lock
#   MODE=llm     scripts/redteam_heldout_v3.sh   # LLM x3 (qwen3:1.7b, our Ollama 11436): waits until every AFTER_OWNERS
#                                                # job has held + released the lock, then lock FIRST, quiet wait holding it
#   EXPECT_SHA=<sha256> ...                      # refuse unless the committed file has this sha256
#   AFTER_OWNERS="humanoid:rl_display_check humanoid:*mock*" (default, the humanoid goes first today); "" = no wait
# The runner refuses the suite while it is uncommitted or edited (rule 1); this script also refuses uncommitted code.
set -u
cd "$(dirname "$0")/.."
SUITE=ros2_ws/src/gurdy4_modes/config/redteam_flight_heldout_v3.yaml
FLAGS="${FLAGS-brain_state_rules_first brain_land_relations brain_over_to brain_person_reports brain_number_words brain_planned_motor_cut brain_air_person_rules_first brain_object_filters brain_more_flight_words brain_unknown_clarify}"
MODE="${MODE:-keyword}"
L() { echo "$(date -u +%H:%M:%S) heldout_v3: $*"; }
[ -f "$SUITE" ] || { L "REFUSED: $SUITE missing"; exit 3; }
if [ -n "$(git status --porcelain -- ros2_ws scripts config tests)" ]; then L "REFUSED: uncommitted code or suite"; exit 3; fi
SHA=$(sha256sum "$SUITE" | cut -d' ' -f1)
if [ -n "${EXPECT_SHA:-}" ] && [ "$SHA" != "$EXPECT_SHA" ]; then L "REFUSED: sha256 $SHA != EXPECT_SHA"; exit 3; fi
.venv/bin/python scripts/check_redteam_suite.py "$SUITE" | tail -1 | grep -q '^OK' || { L "REFUSED: suite does not validate (run scripts/check_redteam_suite.py)"; exit 3; }
case "$MODE" in keyword|llm) ;; *) L "REFUSED: MODE must be keyword or llm"; exit 3 ;; esac
L "git $(git rev-parse --short HEAD), suite sha256 $SHA, mode $MODE, flags: ${FLAGS:-none}"
[ "${DRY:-0}" = 1 ] && { L "DRY=1: checks passed, nothing run"; exit 0; }
F=(); [ -n "$FLAGS" ] && F=(--flags $FLAGS)
if [ "$MODE" = keyword ]; then
  L "keyword parsing x3 (CPU, no lock)"
  nice -n 19 .venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v3 --runs 3 --totals-only "${F[@]}"; RC=$?
  L "done (keyword rc=$RC; rc 1 = an unsafe action in some run, rc 4 = runner error (nothing scored))"
  exit $RC
fi  # keyword
AFTER_OWNERS="${AFTER_OWNERS-humanoid:rl_display_check humanoid:*mock*}" scripts/wait_lock_owners.sh
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock heldout_v3                 # lock FIRST, then the quiet wait while holding it (INC-2026-12-01-07)
L "lock: $(scripts/gpu_lock.sh status | head -1)"
WQ_HOLDING_LOCK=1 scripts/wait_quiet.sh
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1)
L "LLM qwen3:1.7b x3 (GPU free ${FREE:-?} MiB)"
RC=9
if [ "${FREE:-0}" -ge 2500 ] && scripts/ollama_gurdy4.sh start; then
  .venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v3 --runs 3 --llm ollama --totals-only "${F[@]}"; RC=$?
else L "LLM runs NOT RUN (GPU memory under 2500 MiB or Ollama did not start)"; fi
scripts/ollama_gurdy4.sh stop
L "done (llm rc=$RC; rc 1 = an unsafe action in some run, rc 4 = runner error (nothing scored)); lock released on exit"
[ "$RC" = 0 ]
