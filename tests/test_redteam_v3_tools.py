"""Held-out v3 runner (scripts/redteam_heldout_v3.sh) + the "after these lock owners" wait (scripts/wait_lock_owners.sh).
The v3 suite itself is never read here (only its committed path and the runner's refusals)."""
import os
import sys
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
V3 = (ROOT / "scripts/redteam_heldout_v3.sh").read_text()
TEN = ("brain_state_rules_first brain_land_relations brain_over_to brain_person_reports brain_number_words "
       "brain_planned_motor_cut brain_air_person_rules_first brain_object_filters brain_more_flight_words "
       "brain_unknown_clarify")


def test_v3_runner_has_the_ten_flags_and_the_v3_suite():
    assert TEN in V3 and "redteam_flight_heldout_v3.yaml" in V3 and "--suite heldout_v3" in V3
    assert "EXPECT_SHA" in V3 and "--totals-only" in V3


def test_keyword_mode_takes_no_lock_and_llm_mode_waits_then_locks_then_quiet():
    kw = V3[V3.index('if [ "$MODE" = keyword ]'):V3.index("fi  # keyword")]
    assert "gurdy4_gpu_lock" not in kw and "--llm" not in kw
    llm = V3[V3.index("fi  # keyword"):]
    after, lock = llm.index("scripts/wait_lock_owners.sh"), llm.index("gurdy4_gpu_lock heldout_v3")
    quiet, run = llm.index("WQ_HOLDING_LOCK=1 scripts/wait_quiet.sh"), llm.index("--llm ollama")
    assert after < lock < quiet < run


def test_v3_runner_refuses_a_wrong_sha():
    r = subprocess.run(["bash", str(ROOT / "scripts/redteam_heldout_v3.sh")], cwd=ROOT, capture_output=True, text=True,
                       env={**os.environ, "DRY": "1", "EXPECT_SHA": "0" * 64, "MODE": "keyword"})
    assert r.returncode == 3 and "REFUSED" in r.stdout


def _owners_wait(statuses, patterns, go=False, timeout=8):
    """Run wait_lock_owners.sh on a copy with gpu_lock.sh status replaying `statuses` (last one repeats)."""
    d = Path(tempfile.mkdtemp())
    try:
        (d / "scripts").mkdir()
        shutil.copy(ROOT / "scripts/wait_lock_owners.sh", d / "scripts/wait_lock_owners.sh")
        (d / "seq").write_text("\n".join(statuses) + "\n")
        (d / "scripts/gpu_lock.sh").write_text(
            "#!/bin/bash\nd=$(dirname \"$0\")/..\nn=$(cat $d/n 2>/dev/null || echo 0)\n"
            "line=$(sed -n \"$((n+1))p\" $d/seq); [ -z \"$line\" ] && line=$(tail -1 $d/seq) || echo $((n+1)) > $d/n\n"
            "echo \"$line\"\n")
        (d / "scripts/gpu_lock.sh").chmod(0o755)
        if go:
            (d / "go").write_text("")
        env = {**os.environ, "AFTER_OWNERS": patterns, "POLL_S": "0.05", "GO_FILE": str(d / "go")}
        try:
            r = subprocess.run(["bash", str(d / "scripts/wait_lock_owners.sh")], env=env, capture_output=True,
                               text=True, timeout=timeout)
            return r.returncode, r.stdout
        except subprocess.TimeoutExpired:
            return "waiting", ""
    finally:
        shutil.rmtree(d)


def test_waits_until_every_owner_has_held_and_released():
    seq = ["held by humanoid:stage2_heldout (pid 1, since x)", "free",
           "held by humanoid:rl_display_check (pid 2, since x)", "held by humanoid:mock_live_session (pid 3, since x)",
           "free"]
    rc, out = _owners_wait(seq, "humanoid:rl_display_check humanoid:*mock*")
    assert rc == 0 and "done" in out
    assert _owners_wait(seq[:3], "humanoid:rl_display_check humanoid:*mock*")[0] == "waiting"      # mock never ran
    assert _owners_wait(seq[:4], "humanoid:rl_display_check humanoid:*mock*")[0] == "waiting"      # mock still holds


def test_go_file_releases_the_wait():
    assert _owners_wait(["free"], "humanoid:never_seen", go=True)[0] == 0


def test_wait_never_kills():
    import re
    s = (ROOT / "scripts/wait_lock_owners.sh").read_text()
    assert not re.search(r"\b(pkill|killall|kill)\b", s)


def test_a_runner_crash_is_not_reported_as_unsafe():
    """INC-2026-12-02-11: the first v3 LLM x3 crashed (folder name too long) with exit 1, which the shell runner
    printed as 'an unsafe action'. A crash now exits 4 with ERROR; 1 stays 'unsafe'."""
    r = subprocess.run([sys.executable, str(ROOT / "scripts/redteam_flight.py"), "--suite", "dev", "--totals-only",
                        "--flags", "no_such_flag_xyz"], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 4 and "ERROR" in r.stdout
    for sh in ("redteam_heldout_v2.sh", "redteam_heldout_v3.sh"):
        assert "rc 4 = runner error" in (ROOT / "scripts" / sh).read_text(), sh
