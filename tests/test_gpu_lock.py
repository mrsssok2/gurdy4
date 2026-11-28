"""The shared machine-wide lock (scripts/gpu_lock.sh, Terminal 1's mechanism, identical copy in every project) and its
use by gurdy4: a gurdy3-style holder blocks the gurdy4 claw script and vice versa; nested scripts of a batch do not
wait; every container-launching gurdy4 script takes it before `docker run`.
The REAL claw_mission_test.sh runs (offline dry run included) against a TEMPORARY lock file (GPU_LOCK) and a stub
`docker` that only records when `docker run` would start: no Gazebo, the live ~/projects/.gpu_lock is not touched."""
import os
import re
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
GL = ROOT / "scripts/gpu_lock.sh"
STUB = """#!/bin/bash
case "$1" in
  run) echo "start $(date +%s.%N)" >> "$STUB_LOG"; sleep "${STUB_RUN_S:-1}"; echo "end $(date +%s.%N)" >> "$STUB_LOG"; exit 0;;
  *) exit 0;;
esac
"""


def env(tmp_path, **kw):
    b = tmp_path / "bin"
    b.mkdir(exist_ok=True)
    (b / "docker").write_text(STUB)
    (b / "docker").chmod(0o755)
    e = {**os.environ, "PATH": f"{b}:{os.environ['PATH']}", "GPU_LOCK": str(tmp_path / "gpu_lock"),
         "STUB_LOG": str(tmp_path / "docker.log")}
    for k in ("GPU_LOCK_OWNER_PID", "GPU_LOCK_HOLDER_PID", "DRY_RUN", "DRY", "GURDY4_HELDOUT"):
        e.pop(k, None)
    e.update({k: str(v) for k, v in kw.items()})
    return e


def status(e):
    return subprocess.run(["bash", str(GL), "status"], env=e, capture_output=True, text=True).stdout.strip()


def wait_for(pred, timeout=30):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.2)
    return False


def reaped(popen):
    """Start a reaper: an exited but un-reaped owner (zombie) still counts as alive for `tail --pid`, so its lock would
    stay held until the parent calls wait(). Real launchers (bash) reap at once; Popen needs this."""
    import threading
    threading.Thread(target=popen.wait, daemon=True).start()
    return popen


def docker_runs(tmp_path):
    p = tmp_path / "docker.log"
    if not p.exists():
        return []
    return [(l.split()[0], float(l.split()[1])) for l in p.read_text().splitlines()]


def test_gpu_lock_copy_is_the_shared_one():
    s = GL.read_text()
    assert "GPU_LOCK_VERSION=1" in s and "gpu_lock_acquire()" in s
    other = Path.home() / "projects/gurdy3/scripts/gpu_lock.sh"          # read-only comparison
    if other.exists():
        assert other.read_text() == s


def test_gurdy3_style_holder_blocks_the_gurdy4_claw_script(tmp_path):
    e = env(tmp_path, STUB_RUN_S=1)
    hold_s = 60.0                                           # longer than the ~30 s offline dry run: the claw script MUST wait
    t_hold = time.time()
    g3 = reaped(subprocess.Popen(["bash", str(GL), "run", "gurdy3:dummy_can_tries", "--", "sleep", str(hold_s)], env=e,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    assert wait_for(lambda: "gurdy3:dummy_can_tries" in status(e), 10)
    g4 = subprocess.run(["bash", str(ROOT / "scripts/claw_mission_test.sh")], env=e, capture_output=True, text=True,
                        timeout=240)
    g3.wait()
    runs = docker_runs(tmp_path)
    assert g4.returncode == 0, g4.stdout[-2000:] + g4.stderr[-2000:]
    assert runs and runs[0][0] == "start"
    assert runs[0][1] >= t_hold + hold_s - 0.5                            # docker run only after gurdy3 released
    assert "waiting" in g4.stderr and "gurdy3:dummy_can_tries" in g4.stderr


def test_gurdy4_claw_script_blocks_a_gurdy3_style_batch(tmp_path):
    e = env(tmp_path, STUB_RUN_S=6)
    g4 = reaped(subprocess.Popen(["bash", str(ROOT / "scripts/claw_mission_test.sh")], env=e,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    assert wait_for(lambda: "gurdy4:claw_mission_test" in status(e), 120)
    out = tmp_path / "g3_started"
    g3 = subprocess.run(["bash", str(GL), "run", "gurdy3:dummy_can_tries", "--", "bash", "-c",
                         f"date +%s.%N > {out}"], env=e, capture_output=True, text=True, timeout=120)
    g4.wait(timeout=60)
    runs = docker_runs(tmp_path)
    end_g4 = [t for k, t in runs if k == "end"]
    assert g3.returncode == 0 and end_g4
    assert float(out.read_text()) >= end_g4[0] - 0.1                      # gurdy3 started only after gurdy4's run ended
    assert "waiting" in g3.stderr and "gurdy4:claw_mission_test" in g3.stderr


def test_nested_gurdy4_scripts_of_a_batch_do_not_wait(tmp_path):
    e = env(tmp_path)
    lib = ROOT / "scripts/lib_gpu_lock.sh"
    t0 = time.time()
    r = subprocess.run(["bash", "-c", f"source {lib}; gurdy4_gpu_lock batch; "
                        f"timeout 5 bash -c 'source {lib}; gurdy4_gpu_lock child && echo CHILD_OK'"],
                       env=e, capture_output=True, text=True, timeout=30)
    assert "CHILD_OK" in r.stdout and time.time() - t0 < 5
    assert wait_for(lambda: status(e).startswith("free"), 5)            # released when the batch shell exited


def test_dry_runs_never_take_the_lock(tmp_path):
    e = env(tmp_path, DRY=1)
    g3 = subprocess.Popen(["bash", str(GL), "run", "gurdy3:dummy", "--", "sleep", "60"], env=e,
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        assert wait_for(lambda: "gurdy3:dummy" in status(e), 10)
        r = subprocess.run(["bash", str(ROOT / "scripts/claw_mission_test.sh")], env=e, capture_output=True, text=True,
                           timeout=120)
        assert r.returncode == 0 and "DRY=1: stopping before Docker" in r.stdout and not docker_runs(tmp_path)
    finally:
        g3.kill()


def test_every_container_launching_script_takes_the_shared_lock():
    lib = (ROOT / "scripts/lib_gpu_lock.sh").read_text()
    assert 'source "$(dirname "${BASH_SOURCE[0]}")/gpu_lock.sh"' in lib and "gpu_lock_acquire" in lib
    launchers = []
    for p in sorted((ROOT / "scripts").glob("*.sh")):
        if p.name.endswith("_inside.sh") or p.name in ("lib_gpu_lock.sh", "gpu_lock.sh"):
            continue
        code = "\n".join(l.split("#", 1)[0] for l in p.read_text().splitlines())
        if "docker run" in code or re.search(r"scripts/(\w+_test|\$\w+)\.sh|first_flight\.sh|gz_test_main", code):
            launchers.append(p.name)
            via_lib = "gz_test_main" in code and p.name != "lib_gz_test.sh"
            assert "gurdy4_gpu_lock" in code or via_lib, p.name
            if "docker run" in code and not via_lib:
                assert code.index("gurdy4_gpu_lock") < code.index("docker run"), p.name
            assert not re.search(r'until \[ -z "\$\(docker ps', code), p.name
            assert "GPU_LOCK_HELD" not in code and "exec 9" not in code, p.name     # the old own mechanism is gone
    gz = (ROOT / "scripts/lib_gz_test.sh").read_text()
    assert gz.index("gurdy4_gpu_lock") < gz.index("docker run")
    assert {"first_flight.sh", "lib_gz_test.sh", "claw_mission_test.sh", "mode_switch_test.sh", "heldout_claw_v2.sh",
            "heldout_runs.sh", "gazebo_retest.sh", "view_claw_mission.sh", "view_first_flight.sh",
            "rl_train.sh"} <= set(launchers)


def test_unreaped_owner_keeps_the_lock_documented(tmp_path):
    """Property of the shared mechanism (reported to Terminal 1): an owner that has exited but was not reaped by its
    parent keeps the lock; reaping releases it within ~1 s."""
    e = env(tmp_path)
    owner = subprocess.Popen(["bash", str(GL), "run", "gurdy3:dummy", "--", "true"], env=e,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)                                       # exited, not reaped (zombie)
    assert not status(e).startswith("free")
    owner.wait()
    assert wait_for(lambda: status(e).startswith("free"), 5)
