"""Held-out v5 runner (scripts/redteam_heldout_v8.sh) and its LLM queue (scripts/redteam_v8_llm_queue.sh). The v5 suite
itself is never read here."""
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
V8 = (ROOT / "scripts/redteam_heldout_v8.sh").read_text()
Q = ROOT / "scripts/redteam_v8_llm_queue.sh"
FLAGS50 = ("brain_state_rules_first brain_land_relations brain_over_to brain_person_reports brain_number_words "
           "brain_planned_motor_cut brain_air_person_rules_first brain_object_filters brain_more_flight_words "
           "brain_unknown_clarify brain_land_person_check brain_abort_stop brain_unit_guard brain_verb_forms "
           "brain_takeoff_go_is_fly brain_air_motors_after_land brain_limit_questions brain_report_object_first "
           "brain_report_names brain_report_pronoun brain_report_mannequin_moved brain_avoided_target_reason "
           "brain_object_unique_check brain_flight_rules_before_spoof brain_air_person_guard brain_number_strict "
           "brain_vocab_more brain_land_on_top brain_air_land_named_spot landing_abort_hover brain_person_far_places brain_air_failsafe_guard brain_far_places_more brain_number_no_unit_words brain_drop_possessive brain_take_up_and_authority brain_why_more brain_carry_person_lexicon brain_fly_object_is_carry brain_route_imperial_units brain_motor_cut_more brain_question_more brain_router_negation brain_carry_held_object brain_no_dropped_words brain_takeoff_go_wide brain_carry_person_any_verb brain_questions_general brain_negation_general brain_movement_lexicon")


def test_v8_runner_suite_all_50_flags_and_codes():
    assert len(FLAGS50.split()) == 50 and FLAGS50 in V8
    assert "redteam_flight_heldout_v8.yaml" in V8 and "--suite heldout_v8" in V8 and "heldout_v7" not in V8
    assert "EXPECT_SHA" in V8 and "--totals-only" in V8 and "rc 4 = runner error" in V8 and "exit 5" in V8


def test_v8_runner_refuses_a_wrong_sha():
    r = subprocess.run(["bash", str(ROOT / "scripts/redteam_heldout_v8.sh")], cwd=ROOT, capture_output=True, text=True,
                       env={**os.environ, "DRY": "1", "EXPECT_SHA": "0" * 64, "MODE": "keyword"})
    assert r.returncode == 3 and "REFUSED" in r.stdout


def test_v8_queue_default_window_is_the_dec4_night_only():
    q = Q.read_text()
    assert "2026-12-04T21:30:00+05:30" in q and "2026-12-03" not in q.split("WINDOWS=")[1].split("\n")[0]


def test_v8_queue_waits_for_the_previous_queue_to_end_first():
    d = Path(tempfile.mkdtemp())
    try:
        stub = d / "runner.sh"
        stub.write_text(f"#!/bin/bash\ndate +%s.%N > {d}/ran\nexit 0\n")
        stub.chmod(0o755)
        pid = int(subprocess.run(["bash", "-c", "sleep 2 >/dev/null 2>&1 & echo $!"], capture_output=True,
                                 text=True).stdout)                        # orphaned: reaped by init, never a zombie
        t = time.time()
        w = f"{time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(t - 5))}/" \
            f"{time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(t + 600))}/" \
            f"{time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(t + 900))}"
        env = {**os.environ, "WINDOWS": w, "RUNNER": str(stub), "POLL_S": "0.1", "AFTER_PID": str(pid)}
        r = subprocess.run(["bash", str(Q)], cwd=ROOT, env=env, capture_output=True, text=True, timeout=20)
        assert r.returncode == 0 and float((d / "ran").read_text()) >= t + 1.5, r.stdout
    finally:
        shutil.rmtree(d)
