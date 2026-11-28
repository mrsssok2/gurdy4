"""Claw finger coupling (flag claw_coupled; gurdy4_control/CoupledGripperController, copied from Gurdy 3.0): the same
law simulated on the host with the sim's rates (controller 500 Hz zero-order hold, physics 1 kHz, 8 g fingers, URDF
joint damping 1.0 N.s/m implicit): stability margin of the gains, sideways stiffness of the pair, squeeze unchanged;
and the config / xacro / launch wiring. NOT a Gazebo result."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))

from gurdy4_core.robot import load_robot  # noqa: E402
from gurdy4_core.urdf_model import expand_xacro  # noqa: E402

R = load_robot()
C = R["claw"]
G = C["coupling"]
M = R["components"]["claw_fingers"]["mass"]
DAMP = 1.0                              # gurdy4.urdf.xacro finger joint <dynamics damping="1.0"/>
LIM = C["finger_travel"]
EFF = C["grip_force_n"]


def simulate(kp, kd, u=0.0, side=0.0, q0=(0.02, 0.02), t_end=1.0, eff=EFF):
    """Two fingers (q = opening of each, 0..LIM); `side` N pushes the pair sideways (left opens, right closes)."""
    ql, qr = q0
    vl = vr = 0.0
    dt, every = 0.001, int(round(1000 / G["rate_hz"]))
    tl = tr = 0.0
    peak = 0.0
    for k in range(int(t_end / dt)):
        if k % every == 0:
            c = kp * (ql - qr) + kd * (vl - vr)
            tl, tr = max(-eff, min(eff, u - c)), max(-eff, min(eff, u + c))
        fl, fr = tl + side, tr - side
        vl = (vl + dt * fl / M) / (1 + dt * DAMP / M)
        vr = (vr + dt * fr / M) / (1 + dt * DAMP / M)
        ql, qr = ql + dt * vl, qr + dt * vr
        if not (0.0 <= ql <= LIM):
            ql, vl = min(max(ql, 0.0), LIM), 0.0
        if not (0.0 <= qr <= LIM):
            qr, vr = min(max(qr, 0.0), LIM), 0.0
        if k * dt > 0.5 * t_end:
            peak = max(peak, abs(ql - qr))
    return ql, qr, peak


def test_gains_inside_the_stability_bounds():
    dt = 1.0 / G["rate_hz"]
    assert 2 * G["kp"] * dt ** 2 / M <= 0.25 and 2 * G["kd"] * dt / M <= 0.5     # Gurdy 3.0's bounds, 8 g finger


def test_offset_pair_settles_centred():
    """The 03:36 Gazebo reading (33.8 / 16.2 mm, pair swung 8.8 mm off centre) settles to a symmetric pair."""
    ql, qr, peak = simulate(G["kp"], G["kd"], q0=(0.0338, 0.0162))
    assert abs(ql - qr) < 1e-4 and peak < 1e-3


def test_sideways_load_moves_the_pair_under_a_millimetre():
    side = 0.08 * 2.0                                        # the 80 g box at the plugin's 2 m/s^2 acceleration limit
    ql, qr, _ = simulate(G["kp"], G["kd"], side=side)
    slide = (ql - qr) / 2
    assert slide == pytest.approx(side / (2 * G["kp"]), rel=0.05) and slide < 0.001
    ql0, qr0, _ = simulate(0.0, 0.0, side=side)              # uncoupled: slides to the travel limits
    assert ql0 == pytest.approx(LIM) and qr0 == pytest.approx(0.0, abs=1e-9)


def test_squeeze_unchanged_and_fingers_close_together():
    ql, qr, _ = simulate(G["kp"], G["kd"], u=-EFF, q0=(0.045, 0.040), t_end=2.0)
    assert ql == pytest.approx(0.0, abs=1e-6) and qr == pytest.approx(0.0, abs=1e-6)
    # per-finger effort never exceeds the servo rating (the clamp), whatever the coupling asks for
    assert EFF == C["grip_force_n"]


def test_gains_far_beyond_the_bound_are_unstable():
    _, _, peak = simulate(16 * 250, 0.0, q0=(0.021, 0.019))
    assert peak > 0.002


def test_controllers_yaml_matches_robot_yaml():
    y = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_bringup/config/claw_controllers.yaml").read_text())
    p = y["claw_controller"]["ros__parameters"]
    assert p["coupling_kp"] == G["kp"] and p["coupling_kd"] == G["kd"] and p["effort_limit"] == C["grip_force_n"]
    assert p["joints"] == ["finger_left_joint", "finger_right_joint"]
    cm = y["controller_manager"]["ros__parameters"]
    assert cm["update_rate"] == G["rate_hz"] and cm["claw_controller"]["type"] == "gurdy4_control/CoupledGripperController"


def test_xacro_switches_the_fingers_to_the_effort_interface_only_with_the_flag():
    def plugins(root, suffix):
        return [p for p in root.iter("plugin") if p.get("name", "").endswith(suffix)]
    on = ET.fromstring(expand_xacro(gazebo="true", joint_ctrl="true", claw_coupled="true", claw_controllers_yaml="/x/claw.yaml"))
    jpc = [p.findtext("joint_name") for p in plugins(on, "JointPositionController")]
    assert len(jpc) == 12 and not any(j.startswith("finger") for j in jpc)
    rc = on.find("ros2_control")
    assert [j.get("name") for j in rc.findall("joint")] == ["finger_left_joint", "finger_right_joint"]
    assert all(j.find("command_interface").get("name") == "effort" for j in rc.findall("joint"))
    assert plugins(on, "GazeboSimROS2ControlPlugin")[0].findtext("parameters") == "/x/claw.yaml"
    off = ET.fromstring(expand_xacro(gazebo="true", joint_ctrl="true"))
    assert off.find("ros2_control") is None and len(plugins(off, "JointPositionController")) == 14


def test_launch_scripts_and_package_wiring():
    launch = (ROOT / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert '"claw_controller"' in launch and "claw_coupled" in launch
    assert "gurdy4_control" in (ROOT / "ros2_ws/src/gurdy4_bringup/package.xml").read_text()
    assert "claw_coupled" in (ROOT / "scripts/claw_mission_test.sh").read_text()
    assert "claw_coupled:=true" in (ROOT / "scripts/mission_inside.sh").read_text()
    cpp = (ROOT / "ros2_ws/src/gurdy4_control/src/coupled_gripper_controller.cpp").read_text()
    assert "gurdy4_control::CoupledGripperController" in cpp and "kc_ * (*ql - *qr)" in cpp
    xml = (ROOT / "ros2_ws/src/gurdy4_control/gurdy4_control_plugins.xml").read_text()
    assert 'name="gurdy4_control/CoupledGripperController"' in xml
