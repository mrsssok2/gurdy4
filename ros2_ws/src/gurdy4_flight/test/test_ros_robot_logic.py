"""RosRobot logic without ROS (a fake session stands in for rclpy + Gazebo): contact estimate per leg pose, teleport
walking, heading-frame twist + velocity integrator, rigid-leg pose timing, finger commands and the force estimate."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight.ros_robot import FINGER_P_GAIN, RosRobot, standing_heights  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402

CFG, FLAGS, RCFG = load_all(flight_enabled=True, claw_controller=True)
H = standing_heights(RCFG)


class FakeSession:
    def __init__(self, rigid=True):
        self.rigid = rigid
        self.p, self.v, self.rpy, self.t = np.array([0.0, 0.0, H["land"]]), np.zeros(3), (0.0, 0.0, 0.0), 0.0
        self.joints, self.box = {}, None
        self.twists, self.joint_cmds, self.poses = [], {}, []

    def wait(self, dt):
        self.t += dt

    def send_twist(self, vx, vy, vz, en):
        self.twists.append((vx, vy, vz, en))

    def send_joint(self, n, q):
        self.joint_cmds[n] = q

    def set_pose(self, m, x, y, z):
        self.poses.append((m, x, y, z))
        self.p = np.array([x, y, z - 0.01])


def test_standing_heights_from_urdf():
    assert abs(H["land"] - 0.164) < 0.002 and H["crouch"] < H["stand"] < H["tall"]


def test_contact_estimate_and_teleport():
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (1.0, 2.0))
    assert s.poses[-1][:3] == ("gurdy4", 1.0, 2.0)
    st = r.state()
    assert st.feet_contact == 4 and st.z == 0.0
    s.p[2] += 0.3
    s.v[2] = 0.2
    st = r.state()
    assert st.feet_contact == 0 and abs(st.z - 0.3) < 1e-9


def test_twist_is_heading_frame_and_integrator_only_in_the_air():
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.arm(); r.enable_flight_controller(True)
    s.rpy = (0.0, 0.0, math.pi / 2)                   # facing +y
    r.set_velocity(0.0, 0.5, 0.0)                     # world +y = heading +x
    r.step(0.05)
    vx, vy, vz, en = s.twists[-1]
    assert en and abs(vx - 0.5) < 1e-9 and abs(vy) < 1e-9
    assert np.allclose(r.vi, 0.0)                     # on the ground: no integration
    s.p[2] += 0.5
    for _ in range(20):
        r.step(0.05)
    assert r.vi[1] > 0                                 # airborne, v = 0 < command: integrates


def test_rigid_legs_report_the_pose_after_the_move_time():
    s = FakeSession(rigid=True)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("land")
    assert r.state().legs_moving
    for _ in range(14):
        r.step(0.05)
    assert not r.state().legs_moving and not s.joint_cmds          # rigid: nothing published


def test_joint_legs_wait_for_the_joint_states():
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("crouch")
    assert s.joint_cmds["hip_pitch_2"] == RCFG["legs"]["poses"]["crouch"][1]
    for _ in range(20):
        r.step(0.05)
    assert r.state().legs_moving                                    # no joint states yet: not reached
    for i in range(4):
        for j, q in zip(("hip_yaw", "hip_pitch", "knee"), RCFG["legs"]["poses"]["crouch"]):
            s.joints[f"{j}_{i}"] = q
    r.step(0.05)
    assert not r.state().legs_moving


def test_finger_commands_and_force_estimate():
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0), obj=dict(name="box", mass_kg=0.08))
    r.plant.command(0.0, 5.0)
    assert s.joint_cmds["finger_left_joint"] == 0.0
    s.joints.update(finger_left_joint=0.024, finger_right_joint=0.024)        # stalled on a 48 mm object
    assert abs(r.plant.opening() - 0.048) < 1e-12
    assert r.plant.force() == min(RCFG["claw"]["grip_force_n"], FINGER_P_GAIN * 0.024)
    s.joints.update(finger_left_joint=0.002, finger_right_joint=0.002)
    assert r.plant.force() == 1.0


def test_finger_gain_matches_the_xacro():
    import xml.etree.ElementTree as ET
    from gurdy4_core.urdf_model import expand_xacro
    root = ET.fromstring(expand_xacro(gazebo="true", joint_ctrl="true"))
    f = [p for p in root.iter("plugin") if p.findtext("joint_name") == "finger_left_joint"][0]
    assert float(f.findtext("p_gain")) == FINGER_P_GAIN
    assert float(f.findtext("cmd_max")) == RCFG["claw"]["grip_force_n"]


def test_rigid_legs_always_use_the_land_height():
    s = FakeSession(rigid=True)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("stand")
    for _ in range(14):
        r.step(0.05)
    st = r.state()
    assert st.feet_contact == 4 and st.z == 0.0
