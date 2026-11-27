"""First-flight description pieces (offline, no Gazebo): rigid_legs:=land fixes the 12 leg joints in exactly the
land pose, the default stays revolute, the odometry publisher + its bridge entry exist, the launch passes the args."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))

from gurdy4_core.robot import load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, expand_xacro, leg_q  # noqa: E402

CFG = load_robot()
LEG_JOINTS = [f"{j}_{i}" for i in range(4) for j in ("hip_yaw", "hip_pitch", "knee")]


def joints(urdf):
    return {j.get("name"): j for j in ET.fromstring(urdf).iter("joint")}


def test_default_legs_are_revolute():
    js = joints(expand_xacro())
    assert all(js[n].get("type") == "revolute" for n in LEG_JOINTS)


def test_rigid_legs_fixed_in_the_land_pose():
    js = joints(expand_xacro(rigid_legs="land"))
    assert all(js[n].get("type") == "fixed" for n in LEG_JOINTS)
    a, b = URDFModel.from_xacro(), URDFModel.from_xacro(rigid_legs="land")
    q = leg_q(CFG["legs"]["poses"]["land"], 4)
    for i in range(4):
        assert np.allclose(a.point(f"foot_{i}", q), b.point(f"foot_{i}"), atol=1e-9)
    assert np.isclose(a.total_mass(), b.total_mass())


def test_odometry_plugin_and_bridge():
    root = ET.fromstring(expand_xacro(gazebo="true", rigid_legs="land"))
    od = [p for p in root.iter("plugin") if p.get("name") == "gz::sim::systems::OdometryPublisher"]
    assert len(od) == 1 and od[0].findtext("odom_topic") == "/gurdy4/odom"
    br = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_bringup/config/bridge.yaml").read_text())
    e = [b for b in br if b["ros_topic_name"] == "/gurdy4/odom"]
    assert e and e[0]["gz_topic_name"] == "/gurdy4/odom" and e[0]["direction"] == "GZ_TO_ROS"
    topics = {b["ros_topic_name"] for b in br}
    assert {"/gurdy4/cmd_vel_air", "/gurdy4/flight_enable", "/clock"} <= topics


def test_launch_passes_rigid_legs_and_spawn_z():
    s = (ROOT / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert '" rigid_legs:=", rigid_legs' in s and '"-z", spawn_z' in s
    sh = (ROOT / "scripts/first_flight_inside.sh").read_text()
    assert "rigid_legs:=land" in sh and "spawn_z:=" in sh


def test_demo_colours_are_visual_only():
    root = ET.fromstring(expand_xacro(gazebo="true"))
    vis = list(root.iter("visual"))
    assert vis and all(v.find("material") is not None for v in vis)
    assert all(c.find("material") is None for c in root.iter("collision"))
    rings = [v.find("material").get("name") for l in root.findall("link") if l.get("name", "").startswith("arm_")
             for v in l.findall("visual")]
    assert rings.count("ring_orange") == 2 and rings.count("ring_blue") == 2
