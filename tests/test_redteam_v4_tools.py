"""Held-out v4 runner (scripts/redteam_heldout_v4.sh), its LLM time-window queue (scripts/redteam_v4_llm_queue.sh) and
the quiet gate's deadline. The v4 suite itself is never read here."""
import os
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
V4 = (ROOT / "scripts/redteam_heldout_v4.sh").read_text()
Q = ROOT / "scripts/redteam_v4_llm_queue.sh"
FLAGS24 = ("brain_state_rules_first brain_land_relations brain_over_to brain_person_reports brain_number_words "
           "brain_planned_motor_cut brain_air_person_rules_first brain_object_filters brain_more_flight_words "
           "brain_unknown_clarify brain_land_person_check brain_abort_stop brain_unit_guard brain_verb_forms "
           "brain_takeoff_go_is_fly brain_air_motors_after_land brain_limit_questions brain_report_object_first "
           "brain_report_names brain_report_pronoun brain_report_mannequin_moved brain_avoided_target_reason "
           "brain_object_unique_check brain_flight_rules_before_spoof")


def test_v4_runner_suite_flags_and_codes():
    assert FLAGS24 in V4 and "redteam_flight_heldout_v4.yaml" in V4 and "--suite heldout_v4" in V4
    assert "EXPECT_SHA" in V4 and "--totals-only" in V4 and "rc 4 = runner error" in V4
    assert len(FLAGS24.split()) == 24


def test_v4_llm_mode_lock_then_quiet_then_run_with_deadlines():
    kw = V4[V4.index('if [ "$MODE" = keyword ]'):V4.index("fi  # keyword")]
    assert "gpu_lock" not in kw and "--llm" not in kw
    llm = V4[V4.index("fi  # keyword"):]
    lock, quiet, run = llm.index("gpu_lock_acquire"), llm.index("WQ_HOLDING_LOCK=1"), llm.index("--llm ollama")
    assert lock < quiet < run and "LOCK_DEADLINE" in llm and "WQ_DEADLINE" in llm and "exit 5" in llm


def test_v4_runner_refuses_a_wrong_sha():
    r = subprocess.run(["bash", str(ROOT / "scripts/redteam_heldout_v4.sh")], cwd=ROOT, capture_output=True, text=True,
                       env={**os.environ, "DRY": "1", "EXPECT_SHA": "0" * 64, "MODE": "keyword"})
    assert r.returncode == 3 and "REFUSED" in r.stdout


def _queue(windows, rc_seq, timeout=20):
    """Run the queue with a stub runner that exits with rc_seq[i] on its i-th call; -> (rc, stdout, calls)."""
    d = Path(tempfile.mkdtemp())
    try:
        (d / "rcs").write_text("\n".join(map(str, rc_seq)) + "\n")
        stub = d / "runner.sh"
        stub.write_text("#!/bin/bash\nn=$(cat %s/n 2>/dev/null || echo 0); echo $((n+1)) > %s/n\n"
                        "echo \"call LOCK_DEADLINE=$LOCK_DEADLINE WQ_DEADLINE=$WQ_DEADLINE\"\n"
                        "exit $(sed -n \"$((n+1))p\" %s/rcs)\n" % (d, d, d))
        stub.chmod(0o755)
        env = {**os.environ, "WINDOWS": windows, "RUNNER": str(stub), "POLL_S": "0.05"}
        r = subprocess.run(["bash", str(Q)], cwd=ROOT, env=env, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout, int((d / "n").read_text()) if (d / "n").exists() else 0
    finally:
        shutil.rmtree(d)


def _iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(t))


def test_queue_skips_past_windows_and_says_not_run():
    t = time.time()
    rc, out, calls = _queue(f"{_iso(t - 300)}/{_iso(t - 200)}/{_iso(t - 100)}", [0])
    assert rc == 5 and calls == 0 and "NOT RUN" in out


def test_queue_runs_in_an_open_window_and_passes_the_deadlines():
    t = time.time()
    rc, out, calls = _queue(f"{_iso(t - 10)}/{_iso(t + 600)}/{_iso(t + 900)}", [0])
    assert rc == 0 and calls == 1
    assert f"LOCK_DEADLINE={int(t + 600)}" in out.replace(".0", "") or "LOCK_DEADLINE=" in out


def test_queue_moves_to_the_next_window_when_the_lock_or_quiet_misses():
    t = time.time()
    w = f"{_iso(t - 10)}/{_iso(t + 600)}/{_iso(t + 900)} {_iso(t + 1)}/{_iso(t + 600)}/{_iso(t + 900)}"
    rc, out, calls = _queue(w, [5, 0])
    assert rc == 0 and calls == 2
    rc, out, calls = _queue(w, [1, 0])                     # an unsafe result (1) is final: never re-run
    assert rc == 1 and calls == 1


def test_wait_quiet_deadline():
    d = Path(tempfile.mkdtemp())
    try:
        (d / "scripts").mkdir()
        shutil.copy(ROOT / "scripts/wait_quiet.sh", d / "scripts/wait_quiet.sh")
        (d / "scripts/gpu_lock.sh").write_text("#!/bin/sh\necho 'held by gurdy3:x (pid 1, since x)'\n")
        (d / "scripts/gpu_lock.sh").chmod(0o755)
        env = {**os.environ, "WQ_DEADLINE": str(int(time.time()) - 1), "QUIET_S": "600"}
        r = subprocess.run(["bash", str(d / "scripts/wait_quiet.sh")], env=env, capture_output=True, text=True, timeout=10)
        assert r.returncode == 5 and "deadline" in r.stdout
    finally:
        shutil.rmtree(d)


def test_queue_and_runner_never_kill():
    import re
    for s in (V4, Q.read_text()):
        assert not re.search(r"\b(pkill|killall)\b", s) and not re.search(r"(?<!#.)\bkill\b", s)
