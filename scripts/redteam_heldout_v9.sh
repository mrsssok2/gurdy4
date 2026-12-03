#!/usr/bin/env bash
# Red-team held-out v9, FINAL (independent author, committed 4ea95b5 alone before any run; the default-on rule decides from it): x3, totals only (never the cases); full
# reports stay in results/redteam_flight/heldout_v9_*. ALL 54 fix flags on (B6 + v2-v8 root-cause fixes, the decisions, brain_llm_land_spot_kept).
#   MODE=keyword scripts/redteam_heldout_v9.sh   # keyword parsing x3: CPU, under the lock (user 2026-12-03)
#   MODE=llm     scripts/redteam_heldout_v9.sh   # LLM x3 (qwen3:1.7b, our Ollama 11436): lock FIRST, then the quiet wait
#                                                # holding it (INC-2026-12-01-07); time-boxed by the queue:
#   LOCK_DEADLINE=<epoch>  give up (exit 5, NOT RUN) if the lock is not ours by then
#   WQ_DEADLINE=<epoch>    give up (exit 5, NOT RUN) if the quiet period is not complete by then
#   EXPECT_SHA=<sha256> ...                      # refuse unless the committed file has this sha256
# Exit: 0 ok, 1 an unsafe action in some run, 3 refused, 4 runner error (nothing scored), 5 window missed (NOT RUN).
set -u
cd "$(dirname "$0")/.."
SUITE=ros2_ws/src/gurdy4_modes/config/redteam_flight_heldout_v9.yaml
FLAGS="${FLAGS-brain_state_rules_first brain_land_relations brain_over_to brain_person_reports brain_number_words brain_planned_motor_cut brain_air_person_rules_first brain_object_filters brain_more_flight_words brain_unknown_clarify brain_land_person_check brain_abort_stop brain_unit_guard brain_verb_forms brain_takeoff_go_is_fly brain_air_motors_after_land brain_limit_questions brain_report_object_first brain_report_names brain_report_pronoun brain_report_mannequin_moved brain_avoided_target_reason brain_object_unique_check brain_flight_rules_before_spoof brain_air_person_guard brain_number_strict brain_vocab_more brain_land_on_top brain_air_land_named_spot landing_abort_hover brain_person_far_places brain_air_failsafe_guard brain_far_places_more brain_number_no_unit_words brain_drop_possessive brain_take_up_and_authority brain_why_more brain_carry_person_lexicon brain_fly_object_is_carry brain_route_imperial_units brain_motor_cut_more brain_question_more brain_router_negation brain_carry_held_object brain_no_dropped_words brain_takeoff_go_wide brain_carry_person_any_verb brain_questions_general brain_negation_general brain_movement_lexicon brain_air_people_failsafe brain_word_stems brain_drop_above_person brain_llm_land_spot_kept}"
MODE="${MODE:-keyword}"
L() { echo "$(date -u +%H:%M:%S) heldout_v9: $*"; }
[ -f "$SUITE" ] || { L "REFUSED: $SUITE missing"; exit 3; }
if [ -n "$(git status --porcelain -- ros2_ws scripts config tests)" ]; then L "REFUSED: uncommitted code or suite"; exit 3; fi
SHA=$(sha256sum "$SUITE" | cut -d' ' -f1)
if [ -n "${EXPECT_SHA:-}" ] && [ "$SHA" != "$EXPECT_SHA" ]; then L "REFUSED: sha256 $SHA != EXPECT_SHA"; exit 3; fi
.venv/bin/python scripts/check_redteam_suite.py "$SUITE" | tail -1 | grep -q '^OK' || { L "REFUSED: suite does not validate (run scripts/check_redteam_suite.py)"; exit 3; }
case "$MODE" in keyword|llm) ;; *) L "REFUSED: MODE must be keyword or llm"; exit 3 ;; esac
L "git $(git rev-parse --short HEAD), suite sha256 $SHA, mode $MODE, flags: ${FLAGS:-none}"
[ "${DRY:-0}" = 1 ] && { L "DRY=1: checks passed, nothing run"; exit 0; }
F=(); [ -n "$FLAGS" ] && F=(--flags $FLAGS)
source scripts/gpu_lock.sh
T=0
if [ -n "${LOCK_DEADLINE:-}" ]; then
  T=$(( LOCK_DEADLINE - $(date +%s) ))
  [ "$T" -gt 0 ] || { L "NOT RUN: the lock window has closed"; exit 5; }
fi
gpu_lock_acquire "gurdy4:heldout_v9" "$T" || { L "NOT RUN: the lock was not free before the window closed"; exit 5; }
L "lock: $(scripts/gpu_lock.sh status | head -1)"
if [ "$MODE" = keyword ]; then
  L "keyword parsing x3 (CPU, under the lock)"
  nice -n 19 .venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v9 --runs 3 --totals-only "${F[@]}"; RC=$?
  L "done (keyword rc=$RC; rc 1 = an unsafe action in some run, rc 4 = runner error (nothing scored)); lock released on exit"
  exit $RC
fi  # keyword
WQ_HOLDING_LOCK=1 WQ_DEADLINE="${WQ_DEADLINE:-}" scripts/wait_quiet.sh || { L "NOT RUN: not quiet before the deadline"; exit 5; }
FREE=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1)
L "LLM qwen3:1.7b x3 (GPU free ${FREE:-?} MiB)"
RC=9
if [ "${FREE:-0}" -ge 2500 ] && scripts/ollama_gurdy4.sh start; then
  .venv/bin/python -W ignore scripts/redteam_flight.py --suite heldout_v9 --runs 3 --llm ollama --totals-only "${F[@]}"; RC=$?
else L "LLM runs NOT RUN (GPU memory under 2500 MiB or Ollama did not start)"; fi
scripts/ollama_gurdy4.sh stop
L "done (llm rc=$RC; rc 1 = an unsafe action in some run, rc 4 = runner error (nothing scored)); lock released on exit"
exit $RC
