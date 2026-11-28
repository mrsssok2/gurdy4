"""The scripted gentle25 crawl in the mission stack (flag gentle_crawl): gurdy4_walk/crawl_gait.py + RosRobot wiring +
the Gazebo walk check. Host-side: targets, limits and wiring; the physics is the queued Gazebo run (NOT RUN yet)."""
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_walk"))
sys.path.insert(0, str(ROOT))

from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_walk.crawl_gait import DEFAULT_PRESET, CrawlGait  # noqa: E402

MODEL = URDFModel.from_xacro()


def test_default_is_gentle25_and_zero_command_is_the_stand_pose():
    g = CrawlGait(model=MODEL)
    assert DEFAULT_PRESET == "gentle25" and g.crawl.sway_m == 0.025
    stand = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml").read_text())["legs"]["poses"]["stand"]
    assert np.allclose(g.targets(0.05, (0, 0, 0)), [stand] * 4, atol=1e-6) and not g.active


def test_walking_targets_move_one_leg_at_a_time_inside_the_limits_and_stop_cleanly():
    g = CrawlGait(model=MODEL)
    lim = {n: (j.lower, j.upper) for n, j in MODEL.joints.items()}
    for _ in range(int(2 * g.crawl.t_cycle / 0.05)):
        tg = g.targets(0.05, (0.1, 0.0, 0.0))
        for i, q in enumerate(tg):
            for j, v in zip(("hip_yaw", "hip_pitch", "knee"), q):
                lo, hi = lim[f"{j}_{i}"]
                assert lo - 1e-6 <= v <= hi + 1e-6
    assert g.active and g.t > 0
    assert np.allclose(g.targets(0.05, (0, 0, 0)), 0.0, atol=1e-6) and g.t == 0.0 and not g.active


def test_ros_robot_wiring():
    src = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/ros_robot.py").read_text()
    assert 'flags.get("gentle_crawl") and not sess.rigid' in src and "self.teleport_walk = False" in src
    assert "c * vx + s_ * vy, -s_ * vx + c * vy" in src            # world -> body frame
    assert "teleport_walk = True" in src                            # default (flag off) unchanged


def test_walk_check_thresholds_committed_and_script():
    T = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())["walk_check"]
    assert T["goals"] == [[0.5, 0.0], [0.5, 0.3]] and T["pass"]["tilt_max_deg"] == 15.0
    assert T["pass"]["mean_speed_min_mps"] == 0.02 and T["pass"]["goal_err_m"] == 0.10
    sh = (ROOT / "scripts/walk_check_test.sh").read_text()
    assert 'GURDY4_RUN_FLAGS="gentle_crawl"' in sh and "gz_test_main walk_check_test walk" in sh and "NOT_BEFORE" in sh
    inside = (ROOT / "scripts/mission_inside.sh").read_text()
    assert '"$MISSION" = "walk"' in inside


def test_flag_stays_off_in_the_file():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["gentle_crawl"] is False
