"""INC-2026-12-01-01: the quiet-machine gate also needs free RAM (a lock-less CPU job of another project left 1494 MB and
the Gazebo preflight refused the run right after the gate said quiet). Static checks: the gate looks at all three
conditions and never kills anything."""
import re
from pathlib import Path

S = (Path(__file__).resolve().parents[1] / "scripts/wait_quiet.sh").read_text()


def test_gate_checks_lock_gurdy3_and_ram():
    assert "gpu_lock.sh status" in S and "^gurdy3" in S and "free -m" in S
    assert 'MIN_RAM_MB="${MIN_RAM_MB:-3000}"' in S and '"$ram" -ge "$MIN_RAM_MB"' in S
    assert "/proc/loadavg" in S and 'MAX_LOAD="${MAX_LOAD:-3.0}"' in S


def test_gate_never_kills():
    assert not re.search(r"\b(pkill|killall|kill)\b", S.replace("never kills", ""))


# Lock starvation (2026-12-01): the v2 runner waited 600 s for quiet BEFORE taking the lock; at 20:33 gurdy3's vln_eval
# took the lock 4.5 min into its settle, and the humanoid queue (polls every 5 min, locks at once) would win the next
# gap too. Now the runner takes the lock first, then waits for quiet while HOLDING it (WQ_HOLDING_LOCK=1).
import os, subprocess  # noqa: E401,E402

ROOT = Path(__file__).resolve().parents[1]
V2 = (ROOT / "scripts/redteam_heldout_v2.sh").read_text()


def test_v2_runner_takes_the_lock_before_the_quiet_wait():
    lock, quiet = V2.index("gurdy4_gpu_lock heldout_v2"), V2.index("scripts/wait_quiet.sh")
    run = V2.index("scripts/redteam_flight.py")
    assert lock < quiet < run
    assert "WQ_HOLDING_LOCK=1 scripts/wait_quiet.sh" in V2


def _gate(env_extra, status_line):
    """One check (QUIET_S=0) on a copy of the gate with gpu_lock.sh status and docker stubbed."""
    import shutil, tempfile  # noqa: E401
    d = Path(tempfile.mkdtemp())
    (d / "scripts").mkdir()
    shutil.copy(ROOT / "scripts/wait_quiet.sh", d / "scripts/wait_quiet.sh")
    (d / "scripts/gpu_lock.sh").write_text(f"#!/bin/sh\necho '{status_line}'\n")
    (d / "scripts/gpu_lock.sh").chmod(0o755)
    (d / "docker").write_text("#!/bin/sh\n")                   # no containers (the real machine may have some)
    (d / "docker").chmod(0o755)
    env = {**os.environ, "PATH": f"{d}:{os.environ['PATH']}", "QUIET_S": "0", "MIN_RAM_MB": "0", "MAX_LOAD": "999",
           **env_extra}
    try:
        return subprocess.run(["bash", str(d / "scripts/wait_quiet.sh")], env=env, capture_output=True, text=True,
                              timeout=5).returncode
    except subprocess.TimeoutExpired:
        return "waiting"
    finally:
        shutil.rmtree(d)


def test_holding_mode_accepts_only_our_own_lock():
    own = {"WQ_HOLDING_LOCK": "1", "GPU_LOCK_OWNER_PID": "4242"}
    assert _gate(own, "held by gurdy4:heldout_v2 (pid 4242, since 2026-12-01T21:00:00Z)") == 0
    assert _gate(own, "held by gurdy3:vln_eval.sh (pid 466030, since 2026-12-01T20:33:34Z)") == "waiting"
    assert _gate(own, "free") == "waiting"                      # we should hold it: free means something is wrong
    assert _gate({}, "held by gurdy4:heldout_v2 (pid 4242, since x)") == "waiting"   # default mode unchanged
    assert _gate({}, "free") == 0
