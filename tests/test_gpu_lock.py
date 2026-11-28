"""Shared GPU / Gazebo lock (scripts/lib_gpu_lock.sh): waits on the flock, holds it for the whole script, children of
a batch do not re-lock, refuses without the lock file; and every gurdy4 script that starts a container takes it.
Uses a temporary lock file and a stub `docker` on PATH: no Gazebo, no real lock touched."""
import os
import re
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "scripts/lib_gpu_lock.sh"


def env(tmp_path, **kw):
    stub = tmp_path / "bin"
    stub.mkdir(exist_ok=True)
    (stub / "docker").write_text("#!/bin/sh\nexit 0\n")           # `docker ps` -> nothing running
    (stub / "docker").chmod(0o755)
    e = {**os.environ, "PATH": f"{stub}:{os.environ['PATH']}", "GPU_LOCK_FILE": str(tmp_path / "lock")}
    e.pop("GPU_LOCK_HELD", None)
    e.update({k: str(v) for k, v in kw.items()})
    return e


def sh(script, e, timeout=20):
    return subprocess.run(["bash", "-c", f"source {LIB}; {script}"], env=e, capture_output=True, text=True, timeout=timeout)


def test_missing_lock_file_refuses(tmp_path):
    r = sh("gpu_lock_acquire; echo RAN", env(tmp_path))
    assert r.returncode == 3 and "RAN" not in r.stdout and "does not exist" in r.stdout


def test_waits_while_another_holder_has_the_lock(tmp_path):
    e = env(tmp_path)
    (tmp_path / "lock").touch()
    holder = subprocess.Popen(["flock", str(tmp_path / "lock"), "sleep", "2"])
    time.sleep(0.3)
    t0 = time.time()
    r = sh("gpu_lock_acquire; echo RAN", e)
    holder.wait()
    assert r.returncode == 0 and "RAN" in r.stdout and time.time() - t0 >= 1.5


def test_wait_limit_refuses(tmp_path):
    e = env(tmp_path, GPU_LOCK_WAIT_S=1)
    (tmp_path / "lock").touch()
    holder = subprocess.Popen(["flock", str(tmp_path / "lock"), "sleep", "3"])
    time.sleep(0.3)
    r = sh("gpu_lock_acquire; echo RAN", e)
    holder.wait()
    assert r.returncode == 3 and "RAN" not in r.stdout


def test_lock_is_held_for_the_whole_script_and_children_do_not_relock(tmp_path):
    e = env(tmp_path)
    (tmp_path / "lock").touch()
    owner = subprocess.Popen(["bash", "-c", f"source {LIB}; gpu_lock_acquire; "
                              f"bash -c 'source {LIB}; gpu_lock_acquire; echo CHILD_OK'; sleep 2"],
                             env=e, stdout=subprocess.PIPE, text=True)
    time.sleep(1.0)
    probe = subprocess.run(["flock", "-n", str(tmp_path / "lock"), "true"])
    out, _ = owner.communicate(timeout=10)
    assert probe.returncode != 0                     # someone else cannot get it while the script runs
    assert "CHILD_OK" in out and "held by the parent batch" in out


def test_every_container_launching_script_takes_the_lock():
    launchers = []
    for p in sorted((ROOT / "scripts").glob("*.sh")):
        if p.name.endswith("_inside.sh") or p.name == "lib_gpu_lock.sh":
            continue
        s = p.read_text()
        code = "\n".join(l.split("#", 1)[0] for l in s.splitlines())
        runs = "docker run" in code or re.search(r"scripts/(\w+_test|\$\w+)\.sh|first_flight\.sh|gz_test_main", code)
        if runs:
            launchers.append(p.name)
            via_lib = "gz_test_main" in code and p.name != "lib_gz_test.sh"   # the lock is taken inside gz_test_main
            assert "gpu_lock_acquire" in code or via_lib, p.name
            if "docker run" in code and not via_lib:
                assert code.index("gpu_lock_acquire") < code.index("docker run"), p.name
            assert not re.search(r'until \[ -z "\$\(docker ps', code), p.name        # no more "wait until empty" launching
    lib = (ROOT / "scripts/lib_gz_test.sh").read_text()
    assert lib.index("gpu_lock_acquire") < lib.index("docker run")
    assert {"first_flight.sh", "lib_gz_test.sh", "claw_mission_test.sh", "mode_switch_test.sh", "heldout_claw_v2.sh", "heldout_runs.sh", "gazebo_retest.sh",
            "view_claw_mission.sh", "view_first_flight.sh", "rl_train.sh"} <= set(launchers)
