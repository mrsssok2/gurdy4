"""INC-2026-12-03-13/14 (grasp VLA Gazebo dev check 1/10): the demo plans must stay inside the scripted teacher's envelope,
and every episode starts from a fresh Gazebo stack (the held-out claw tries run that way; the teleport reset never
recovered the legs). Replay of the 10 dev-check plans (results/vla_demos/20261203_170733)."""
import math
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_core import vla_record as R  # noqa: E402

# (seed, outcome in Gazebo, box_yaw rad, land_dx, land_dy) of the dev check
DEV = [(0, "success", -0.11, 0.0127, 0.0009), (1, "hip_yaw", 0.37, 0.0126, -0.0004), (2, "hip_yaw", -0.62, -0.0037, 0.0063),
       (3, "residual", -0.18, 0.0137, 0.0138), (4, "hip_yaw", -0.15, -0.009, -0.004), (5, "hip_yaw", 0.41, 0.0015, 0.0242),
       (8, "no_start", -0.52, -0.0181, -0.0107), (9, "no_start", -0.5, -0.0233, -0.0009)]


def test_plans_stay_in_the_validated_envelope():
    for s in range(300):
        p = R.episode_plan(s)
        assert abs(p["box_yaw"]) <= math.radians(5.0) + 1e-9
        assert math.hypot(p["land_dx"], p["land_dy"]) <= 0.015 + 1e-4


def test_feasibility_filter_rejects_the_dev_check_hip_yaw_failures():
    from gurdy4_flight.vla_demos import teacher_feasible
    got = {s: teacher_feasible({"box_yaw": y, "land_dx": dx, "land_dy": dy})[0] for s, _, y, dx, dy in DEV}
    assert got[0] is True                                             # the one Gazebo success
    for s in (1, 2, 3, 4, 5, 8, 9):                                   # every hip-yaw / residual case and the big yaws
        assert got[s] is False, s


def test_inside_script_runs_a_fresh_stack_per_episode():
    s = (ROOT / "scripts/mission_inside.sh").read_text()
    blk = s[s.index('if [ "$MISSION" = "vla_demos" ]; then'):]
    assert "while " in blk and "ros2 launch" in blk and "--guard" in blk and "--summarise" in blk
    assert blk.index("ros2 launch") < blk.index("vla_record.py --n 1")


def test_cli_guard_and_summary(tmp_path):
    env = {"PATH": "/usr/bin:/bin", "VLA_DISK_PATH": "/", "HOME": str(tmp_path)}
    py = str(ROOT / ".venv/bin/python")
    ok = subprocess.run([py, "scripts/vla_record.py", "--guard", "--seed0", "0", "--out", str(tmp_path)], cwd=ROOT, env=env,
                        capture_output=True, text=True)
    assert ok.returncode == 0, ok.stderr
    late = subprocess.run([py, "scripts/vla_record.py", "--guard", "--seed0", "0", "--out", str(tmp_path)], cwd=ROOT,
                          env={**env, "VLA_DEADLINE": "1"}, capture_output=True, text=True)
    assert late.returncode == 7 and "deadline" in late.stdout
    r = subprocess.run([py, "scripts/vla_record.py", "--summarise", str(tmp_path / "eps"), "--summary",
                        str(tmp_path / "summary.json")], cwd=ROOT, env=env, capture_output=True, text=True)
    import json
    d = json.loads((tmp_path / "summary.json").read_text())
    assert r.returncode == 1 and d["pass"] is False and d["diag"]["outcomes"] == []
