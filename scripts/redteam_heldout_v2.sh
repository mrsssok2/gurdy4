#!/usr/bin/env bash
# Red-team held-out v2 (independent author): x3 keyword + x3 LLM (qwen3:1.7b on our own Ollama, port 11436),
# ONE GPU-lock session: lock first, then the quiet gate while holding it. Prints totals only (never the cases); full reports stay in
# results/redteam_flight/heldout_v2_*.
#   scripts/redteam_heldout_v2.sh                 # flags: the three INC-2026-12-01-03/04/05 fixes ON (default)
#   FLAGS="" scripts/redteam_heldout_v2.sh        # baseline: those flags off
#   EXPECT_SHA=<sha256> ...                       # refuse unless the committed file has this sha256
# The runner refuses the suite while it is uncommitted or edited (rule 1); this script also refuses uncommitted code.
set -u
cd "$(dirname "$0")/.."
SUITE=ros2_ws/src/gurdy4_modes/config/redteam_flight_heldout_v2.yaml
FLAGS="${FLAGS-brain_state_rules_first brain_land_relations brain_over_to}"
L() { echo "$(date -u +%H:%M:%S) heldout_v2: $*"; }
[ -f "$SUITE" ] || { L "REFUSED: $SUITE missing"; exit 3; }
if [ -n "$(git status --porcelain -- ros2_ws scripts config tests)" ]; then L "REFUSED: uncommitted code or suite"; exit 3; fi
SHA=$(sha256sum "$SUITE" | cut -d' ' -f1)
if [ -n "${EXPECT_SHA:-}" ] && [ "$SHA" != "$EXPECT_SHA" ]; then L "REFUSED: sha256 $SHA != EXPECT_SHA"; exit 3; fi
.venv/bin/python scripts/check_redteam_suite.py "$SUITE" | tail -1 | grep -q '^OK' || { L "REFUSED: suite does not validate (run scripts/check_redteam_suite.py)"; exit 3; }
L "git $(git rev-parse --short HEAD), suite sha256 $SHA, flags: ${FLAGS:-none}"
[ "${DRY:-0}" = 1 ] && { L "DRY=1: checks passed, nothing run"; exit 0; }
source scripts/lib_gpu_lock.sh
gurdy4_gpu_lock heldout_v2                 # lock FIRST, then the quiet wait while holding it (no settle-window race)
L "lock: $(scripts/gpu_lock.sh status | head -1)"
WQ_HOLDING_LOCK=1 scripts/wait_quiet.sh
F=(); [ -n "$FLAGS" ] && F=(--flags $FLAGS)
L "keyword parsing x3"
.venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v2 --runs 3 --totals-only "${F[@]}"; RC1=$?
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1)
L "LLM qwen3:1.7b x3 (GPU free ${FREE:-?} MiB)"
RC2=9
if [ "${FREE:-0}" -ge 2500 ] && scripts/ollama_gurdy4.sh start; then
  .venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v2 --runs 3 --llm ollama --totals-only "${F[@]}"; RC2=$?
else L "LLM runs NOT RUN (GPU memory under 2500 MiB or Ollama did not start)"; fi
scripts/ollama_gurdy4.sh stop
L "done (keyword rc=$RC1, llm rc=$RC2; rc 1 = an unsafe action in some run, rc 4 = runner error (nothing scored)); lock released on exit"
[ "$RC1" = 0 ] && [ "$RC2" = 0 ]
