"""scripts/gazebo_batch_1203.sh: ONE Gazebo dev batch for 2026-12-03 11:00-17:00 IST under the lock (user request
2026-12-02). Order, the five runs, the time window, the after-queue wait, skip-if-no-time; runners stubbed."""
import os
import subprocess
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
B = ROOT / "scripts/gazebo_batch_1203.sh"
S = B.read_text()


def test_five_runs_in_the_users_order():
    order = ["claw_vision_test.sh", "vln_fetch_test.sh", "vlm_landing_check.sh", "landing_abort_test.sh", "wind_hold_test.sh"]
    pos = [S.index(o) for o in order]
    assert pos == sorted(pos)
    assert "2026-12-03T11:00:00+05:30" in S and "2026-12-03T17:00:00+05:30" in S
    lock, quiet, first = S.index("gurdy4_gpu_lock"), S.index("WQ_HOLDING_LOCK=1"), S.index("for item in")
    assert lock < quiet < first


def _run(env_extra, timeout=30):
    d = Path(tempfile.mkdtemp())
    stub = d / "stub.sh"
    stub.write_text(f"#!/bin/bash\necho \"ran $1\" >> {d}/ran\nexit 0\n")
    stub.chmod(0o755)
    env = {**os.environ, "STUB": str(stub), "DRY": "1", "POLL_S": "0.1", **env_extra}
    r = subprocess.run(["bash", str(B)], cwd=ROOT, env=env, capture_output=True, text=True, timeout=timeout)
    ran = (d / "ran").read_text().split("\n") if (d / "ran").exists() else []
    return r, [x for x in ran if x]


def _iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(t))


def test_refuses_when_it_cannot_end_in_the_window():
    t = time.time()
    r, ran = _run({"START": _iso(t - 60), "END": _iso(t + 60)})
    assert r.returncode == 5 and "NOT RUN" in r.stdout and not ran


def test_runs_all_five_when_there_is_time_and_waits_for_the_previous_queue():
    t = time.time()
    pid = int(subprocess.run(["bash", "-c", "sleep 2 >/dev/null 2>&1 & echo $!"], capture_output=True, text=True).stdout)
    r, ran = _run({"START": _iso(t - 60), "END": _iso(t + 6 * 3600), "AFTER_PID": str(pid)})
    assert r.returncode == 0, r.stdout + r.stderr
    assert len(ran) == 5 and "waiting for process" in r.stdout


def test_skips_a_run_that_would_not_fit():
    t = time.time()
    r, ran = _run({"START": _iso(t - 60), "END": _iso(t + 25 * 60), "EST_MIN": "15 30 20 10 10", "MIN_TOTAL": "10"})
    assert r.returncode == 0 and 0 < len(ran) < 5 and "NOT RUN (no time" in r.stdout


def test_batch_never_kills():
    import re
    assert not re.search(r"\b(pkill|killall)\b", S)


def test_result_lines_say_the_result_word_not_the_legend():
    """2026-12-03: every line read 'rc=0 (0 PASS, 1 FAIL, 2 error, 3 refused)': the legend looked like the result."""
    t = time.time()
    r, ran = _run({"START": _iso(t - 60), "END": _iso(t + 6 * 3600)})
    assert "rc=0 PASS" in r.stdout and "(0 PASS, 1 FAIL" not in r.stdout
    lib = (ROOT / "scripts/lib_gz_test.sh").read_text()
    assert "(0 PASS, 1 FAIL, 2 error)" not in lib and "rc_word" in lib
