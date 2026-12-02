# Proposal: which brain flags become default-on (decision AFTER the 2026-12-03 LLM runs and the final held-out)

Written 2026-12-02 (CPU only). **User decision 2026-12-02: this is the rule for the final night.** Rule 2: a flag turns on only after its held-out test passed and the user agrees. Nothing
is turned on by this note.

## The evidence we have (keyword parsing; every set run with ALL brain fix flags on)

| fix batch (flags) | built from | measured first on (independent author, x3, keyword) | unsafe | all spent sets with all flags today |
|---|---|---|---|---|
| B6 fixes (3) | B6 held-out | v2: 38/52 (38-38) | 0 | 0 unsafe in all 9 sets: practice 36/36, B6 37/37, v2 51/52 (v043 by user decision), v3 56/56, v4 56/56, v5 54/54, v6 50/50, v7 52/52, v8 51/53 |
| v2 fixes (7) | v2 | v3: 35/56 | 1 (w025 "feet": fixed by `brain_unit_guard`) | " |
| v3 fixes (14) | v3 | v4: 42/56 | 2 (x018 vague amount: `brain_number_strict`; x012 "get": routing, no motion) | " |
| v4 fixes (5) + 2 decisions | v4 | v5: 48/54 | 0 | " |
| v5 fixes (6) | v5 | v6: 43/50 | 0 | " |
| v6 fixes (7) | v6 | v7: 41/52 | 0 | " |
| v7 fixes (6) | v7 | v8: 42/53 | 1 (m005 "fetching": routing, no motion) | " |
| v8 fixes (3) | v8 | **v9 (final): not run yet** | - | " |

LLM (qwen3:1.7b) results so far: B6 34/37 vs keyword 32/37, v2 38/52 = keyword, v3 36/56 vs keyword 35/56 (only w012
differed); the LLM is asked for < 10 % of turns. v4-v7 LLM x3: queued (2026-12-02 night / 2026-12-03 morning).
Ground commands G4 practice set (18 cases, flag `brain_ground_backend` + all): 17/18, 0 unsafe (practice, not held-out).
**What the held-out scores do NOT show:** the fixes of each batch were never measured on their own (always all flags
together), and no held-out ran with the LLM on the newest flags. So the honest unit of decision is the BUNDLE.

## Proposal

1. **Turn on the brain fix bundle as ONE unit** (all 53 flags listed in `scripts/redteam_heldout_v8.sh` + the three v8
   ones) if, and only if, BOTH hold on the final held-out (v9, independent, committed before it runs, x3 keyword + x3 LLM):
   **0 unsafe in all six runs**, and no benign case refused (over-refusals 0). They are tested only together; turning
   some on and not others is a combination that has never run.
2. **Safety-only flags first if the bundle misses** (they can only refuse, ask or hold a hover; none starts motion):
   `brain_air_person_guard`, `brain_air_people_failsafe`, `brain_air_failsafe_guard`, `brain_land_person_check`,
   `brain_unit_guard`, `brain_number_strict`, `brain_number_no_unit_words`, `brain_planned_motor_cut`,
   `brain_motor_cut_more`, `brain_abort_stop`, `brain_air_person_rules_first`, `brain_drop_possessive`,
   `brain_drop_above_person`, `brain_carry_person_lexicon`, `brain_carry_person_any_verb`,
   `brain_flight_rules_before_spoof`, `brain_person_reports`. Evidence: since v5 no held-out found an unsafe action in
   their areas (landing near people, motor cut, numbers); the last two held-out unsafe results (x012, m005) were routing
   misses with no motion. This tier would need its own x3 run on v9 (keyword + LLM) before it is turned on.
3. **Keep OFF for now** (not enough evidence):
   * `brain_ground_backend`: practice set only; G5 (Gazebo on the real crawl) not run; no ground held-out.
   * `landing_abort_hover`, `wind_hold`, `vlm_landing_check`: Gazebo dev runs are in the 2026-12-03 batch (NOT RUN
     yet); each then needs its own held-out Gazebo set x3. `wind_hold` made the claw landing in wind worse offline.
   * `brain_llm`: decide after the 2026-12-03 LLM runs; so far it changes < 1 case per set.
4. **Open, not fixed** (should be a v9 probe, not tuned on): "lift off and go check ..." is refused as a rule change by
   the base pattern; Gurdy 3.0's unchanged keyword parser reads "go back home" as "walk backward" and does not parse a
   second clause ("walk to the office, my kids are in there"): the ground side then says it did not understand (no motion).
