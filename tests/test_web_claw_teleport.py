"""INC-2026-12-05-04 / -05 (live web demo "fetch the green box" on the Gazebo robot, run results/web_robot/20261205_061619):
* the teleported walk home (Gazebo has no gait unless gentle_crawl: WalkTo jumps to the goal) left the held box behind,
  so the claw's geometric check reported a slip that never happened physically -> a teleport now carries a SECURED
  object along, keeping its offset to the body;
* the website showed "holding 80 g" after the slip (the robot reports holding for both "holding" and "lost", on
  purpose) -> the Claw box shows the claw's own state; a teleported walk is labelled as such on the page."""
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))


def test_teleport_carries_a_secured_object_with_its_offset():
    from gurdy4_flight.ros_robot import carried_object_xy
    assert carried_object_xy((0.8, 0.8), (0.805, 0.79), (0.0, 0.0)) == (0.005, -0.01)
    assert carried_object_xy((1.0, 2.0), (1.0, 2.0), (3.5, -1.0)) == (3.5, -1.0)


def test_ros_teleport_uses_it_only_for_a_secured_hold():
    s = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/ros_robot.py").read_text()
    t = s[s.index("    def teleport_to(self, x, y):"):]
    t = t[:t.index("\n    def ", 10)]
    assert "carried_object_xy" in t and "secured" in t and '"holding"' in t and "set_pose" in t


def _host_with(state, secured, teleport=False):
    from gurdy4_web.host import WebHost
    h = WebHost(realtime=False)
    h.c.r.claw.state = state
    h.c.r.claw.secured = secured
    if state in ("holding", "lost"):
        h.c.r.obj.held = True
    h.c.r.teleport_walk = teleport
    return h


def test_claw_box_shows_the_claws_own_state():
    assert _host_with("lost", False).state()["claw"].startswith("lost")
    assert _host_with("holding", True).state()["claw"] == "holding 80 g"
    assert "not secured" in _host_with("holding", False).state()["claw"]
    assert _host_with("open", False).state()["claw"] == "open"


def test_teleported_walking_is_labelled():
    assert _host_with("open", False, teleport=True).state()["walk"] == "teleport"
    assert _host_with("open", False).state()["walk"] == "real"
    js = (ROOT / "gurdy4_web/app/app.js").read_text()
    assert "teleported" in js
