"""Final held-out v9 runner + tonight's queue (no suite content is read here)."""
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
V9 = (ROOT / "scripts/redteam_heldout_v9.sh").read_text()
Q = (ROOT / "scripts/redteam_v9_queue.sh").read_text()


def test_runner_uses_v9_all_54_flags_and_the_lock_for_both_modes():
    assert "redteam_flight_heldout_v9.yaml" in V9 and "--suite heldout_v9" in V9 and "heldout_v8" not in V9
    flags = V9.split('FLAGS="${FLAGS-', 1)[1].split('}"', 1)[0].split()
    assert len(flags) == 54 == len(set(flags)) and "brain_llm_land_spot_kept" in flags and "brain_word_stems" in flags
    assert V9.index("gpu_lock_acquire") < V9.index('if [ "$MODE" = keyword ]')


def test_queue_waits_for_the_gurdy3_jobs_then_keyword_then_llm():
    assert "AFTER_PIDS" in Q and Q.index("MODE=keyword") < Q.index("MODE=llm")


def test_queue_order_on_stubs(tmp_path):
    stub = tmp_path / "runner.sh"
    stub.write_text('#!/usr/bin/env bash\necho "ran $MODE"\nexit 0\n')
    stub.chmod(0o755)
    r = subprocess.run(["bash", str(ROOT / "scripts/redteam_v9_queue.sh")], capture_output=True, text=True,
                       env={"PATH": "/usr/bin:/bin", "RUNNER": str(stub), "POLL_S": "0"}, timeout=30)
    assert r.returncode == 0 and r.stdout.index("ran keyword") < r.stdout.index("ran llm")
