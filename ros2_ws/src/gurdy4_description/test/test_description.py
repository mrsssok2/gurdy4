"""Offline description checks (seconds): xacro expands, budget == URDF, every check in gurdy4_core.checks passes, and
the checks really catch a bad design (heavier battery, legs under the props).
Run: .venv/bin/python -m pytest ros2_ws/src/gurdy4_description/test"""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))

from gurdy4_core.checks import run_checks  # noqa: E402
from gurdy4_core.robot import ROBOT_YAML, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402


@pytest.fixture(scope="module")
def model():
    return URDFModel.from_xacro()


def test_joint_counts(model):
    kinds = [j.type for j in model.joints.values()]
    assert kinds.count("revolute") == 12 and kinds.count("continuous") == 4 and kinds.count("prismatic") == 2


def test_all_checks_pass(model):
    bad = [(c.name, c.value, c.limit) for c in run_checks(model=model) if not c.ok]
    assert not bad, bad


def test_gazebo_variant_expands():
    from gurdy4_core.urdf_model import expand_xacro
    txt = expand_xacro(gazebo=True, lidar=True, cameras=True)
    assert txt.count("MulticopterMotorModel") == 4 and "MulticopterVelocityControl" in txt and "gpu_lidar" in txt


def _variant(tmp_path, change):
    cfg = load_robot()
    change(cfg)
    p = tmp_path / "robot.yaml"
    p.write_text(yaml.safe_dump(cfg))
    return cfg, URDFModel.from_xacro(robot_yaml=p)


def test_checks_catch_heavy_battery(tmp_path):
    def heavy(c):
        c["components"]["battery"]["mass"] = 0.60       # 1.62 kg total: over the 1.5 kg target
    cfg, m = _variant(tmp_path, heavy)
    bad = {c.name for c in run_checks(cfg, m) if not c.ok}
    assert "total mass (no payload)" in bad


def test_checks_catch_weak_motors(tmp_path):
    def weak(c):
        c["rotors"]["max_thrust_n"] = 6.5               # ~660 gf per motor: T/W 1.97 with payload
    cfg, m = _variant(tmp_path, weak)
    bad = {c.name for c in run_checks(cfg, m) if not c.ok}
    assert "T/W with design payload" in bad


def test_checks_catch_legs_under_props(tmp_path):
    def under(c):
        c["legs"]["angles_deg"] = [45, 135, 225, 315]   # legs under the arms
    cfg, m = _variant(tmp_path, under)
    bad = {c.name for c in run_checks(cfg, m) if not c.ok}
    assert "legs outside prop discs (flight poses)" in bad
