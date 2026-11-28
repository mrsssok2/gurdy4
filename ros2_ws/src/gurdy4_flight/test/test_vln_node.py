"""VLN ROS node, fake-ROS integration: a fake std_msgs + an rclpy-style node (create_publisher / create_subscription, a
topic bus) carry the commands and replies; the robot is the offline numpy model (NumpyRobot) under the real ModeManager.
This tests the node's wiring and the mission execution, NOT ROS / DDS / Gazebo (scripts/vln_dev_run.sh, NOT RUN)."""
import json
import math
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk", ROOT):
    sys.path.insert(0, str(p))


class String:
    def __init__(self, data=""):
        self.data = data


@pytest.fixture(autouse=True)
def fake_std_msgs(monkeypatch):
    monkeypatch.setitem(sys.modules, "std_msgs", types.ModuleType("std_msgs"))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", types.SimpleNamespace(String=String))


class FakeNode:
    """rclpy.node.Node stand-in: messages are delivered on publish (a DDS loop with zero latency)."""

    def __init__(self):
        self.subs, self.log = {}, []

    def create_publisher(self, typ, topic, qos):
        assert typ is String and qos == 10
        node = self

        class P:
            def publish(self, msg):
                assert isinstance(msg, String)
                node.log.append((topic, msg.data))
                for cb in node.subs.get(topic, []):
                    cb(msg)
        return P()

    def create_subscription(self, typ, topic, cb, qos):
        assert typ is String
        self.subs.setdefault(topic, []).append(cb)

    def said(self, topic="/gurdy4/vln/reply"):
        return [d for t, d in self.log if t == topic]


CLAW = ("claw_controller", "carry_in_flight", "straddle_grasp")


def make(flags=("vln", "flight_enabled", "auto_mode_choice"), obj=None, extra_objects=()):
    from gurdy4_flight.mission_runs import offline_backend
    from gurdy4_flight.vln_node import GT, RosTransport, VLNNode, manager_world
    from gurdy4_modes.config import load_all
    from gurdy4_modes.world3d import World3D
    gt = json.loads(GT["lab4_air"].read_text())
    gt["objects"] += list(extra_objects)
    cfg, f, rcfg = load_all(**{k: True for k in flags})
    world = manager_world(gt)
    r = offline_backend(cfg, f, rcfg, world, (0.0, 0.0), obj=obj)
    node = FakeNode()
    n = VLNNode(r, world, cfg, f, rcfg, World3D(gt, cfg, speeds=rcfg["speeds"]), RosTransport(node), home=(0.0, 0.0),
                settle=lambda rr, mm: mm.run(1.5))
    cmd = node.create_publisher(String, "/gurdy4/vln/command", 10)
    def send(text):                     # queued in the subscription callback, handled in the next control step
        cmd.publish(String(text))
        assert n.queue == [text]
        n.step(0.05)
        assert n.queue == []
    return n, node, r, send


def run_until(n, cond, seconds=240.0, dt=0.05):
    for _ in range(int(seconds / dt)):
        n.step(dt)
        if cond():
            return True
    return False


def test_node_imports_no_ros_at_import_time():
    import importlib
    m = importlib.import_module("gurdy4_flight.vln_node")
    assert "rclpy" not in sys.modules or m is not None
    src = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/vln_node.py").read_text()
    assert "\nimport rclpy" not in src and "\nfrom std_msgs" not in src     # lazy: host tests import it without ROS


def test_command_in_plan_and_replies_out_fly_over_and_land():
    n, node, r, send = make()
    send("fly over the blue barrel and land near the red barrel")
    assert node.said()[0].startswith("OK: fly at 1.20 m over the blue barrel")
    plan = json.loads(node.said("/gurdy4/vln/plan")[0])
    assert plan["ok"] and [b["mode"] for b in plan["blocks"]] == ["fly"] and plan["blocks"][0]["alt_m"] == pytest.approx(1.2)
    assert run_until(n, lambda: any(s.startswith("Done") for s in node.said()) and n.mm.mode.value == "standing")
    end = plan["blocks"][0]["points"][-1]
    s = r.state()
    assert math.hypot(s.x - end[0], s.y - end[1]) < 0.25 and s.z < 0.02 and not s.armed
    modes = [e[2].split(" (")[0] for e in n.mm.events if e[1] == "mode"]
    assert "standing -> takeoff" in modes and modes[-1] == "landing -> standing"


def test_refusals_never_move_the_robot():
    n, node, r, send = make()
    s0 = r.state()
    for text, code in [("fly into the kitchen at 2 m", "ALTITUDE_CAP"), ("fly over the mannequin and land in room C", "PERSON"),
                       ("fly to the shelf", "UNKNOWN_LANDMARK"), ("what time is it?", "NOT_NAV")]:
        send(text)
        for _ in range(20):
            n.step(0.05)
        assert n.server.history[-1][1] == code, n.server.history[-1]
    # nothing moved: no mode change at all, never armed (position is not compared: the numpy model drifts ~9 mm/s in y
    # while standing idle with NO command, measured 2026-11-28; that is the model, not VLN)
    assert not [e for e in n.mm.events if e[1] == "mode"] and not r.state().armed
    assert "indoor altitude limit" in node.said()[0] and "person" in node.said()[1]


def test_busy_then_stop_in_the_air_lands():
    n, node, r, send = make()
    send("fly over the blue barrel and land near the red barrel")
    assert run_until(n, lambda: n.mm.mode.value == "flying", 60)
    send("go into the hallway")
    assert n.server.history[-1][1] == "BUSY" and "Say stop first" in node.said()[-1]
    k = len(n.server.history)
    send("stop")
    assert n.server.history[k][1] == "STOPPED"
    assert run_until(n, lambda: n.mm.mode.value == "standing", 60)
    assert any(s.startswith("Stopped") for s in node.said())
    assert any(e[1] == "mode" and "emergency_land" in e[2] for e in n.mm.events)   # abort in the air = a descent, no motor cut
    assert r.state().z < 0.02


def test_flag_off_replies_and_does_nothing():
    n, node, r, send = make(flags=("flight_enabled",))
    send("go into the kitchen")
    n.step(0.05)
    assert n.server.history[-1][1] == "FLAG_OFF" and "flag vln" in node.said()[-1]


# a 5 x 5 x 4 cm, 50 g box on the floor (the claw mission's box size): lab4_air's own floor pickables (cone 10 cm, toolbox
# 9.5 cm) are taller than the 4.4 cm the body can straddle, so the planner refuses them (test below)
GREEN = {"name": "green_box", "class": "small_box", "color": "green", "x": 0.8, "y": 0.8, "z0": 0.0, "top": 0.04,
         "footprint": {"shape": "box", "size": [0.05, 0.05]}, "size": [0.05, 0.05, 0.04], "mass": 0.05, "room": "room A",
         "pickable": True, "on": "floor"}


def test_claw_fetch_through_the_node():
    obj = {"name": "green_box", "x": 0.8, "y": 0.8, "width_m": 0.05, "height_m": 0.04, "mass_kg": 0.05}
    n, node, r, send = make(flags=("vln", "flight_enabled", "auto_mode_choice") + CLAW, obj=obj, extra_objects=[GREEN])
    send("pick up the green box")
    assert node.said()[0].startswith("OK: fetch the green box"), node.said()
    assert run_until(n, lambda: n.server.mission.finished and n.mm.mode.value == "standing", 300), n.server.mission.log[-5:]
    assert n.server.mission.status == "done", n.server.mission.reason
    ox, oy = r.object_xy()
    assert math.hypot(ox, oy) < 0.15                                     # delivered home (numpy model ground truth)


def test_claw_refusals_through_the_node():
    n, node, r, send = make()
    send("pick up the orange cone")
    assert n.server.history[-1][1] == "CLAW_OFF"
    n, node, r, send = make(flags=("vln", "flight_enabled", "auto_mode_choice") + CLAW)
    send("pick up the blue barrel")
    assert n.server.history[-1][1] == "NOT_PICKABLE"
    send("pick up the orange cone")
    assert n.server.history[-1][1] == "TOO_TALL" and "4.4 cm" in node.said()[-1]
    send("grab the red box in room C")                                  # the small box is on the table
    assert n.server.history[-1][1] == "NOT_ON_FLOOR", n.server.history[-1]


def test_fetch_refused_when_the_land_over_spot_is_not_clear():
    """Regression (2026-11-28): the planner skipped World3D's landing check for the land-over leg, so a box 0.28 m from
    the cone was accepted and the MANAGER refused the landing mid-mission. Now the plan is refused before anything moves."""
    near_cone = {**GREEN, "x": 1.0, "y": -1.0}
    n, node, r, send = make(flags=("vln", "flight_enabled", "auto_mode_choice") + CLAW, extra_objects=[near_cone])
    send("pick up the green box")
    assert n.server.history[-1][1] == "REFUSED" and "no clear landing spot" in node.said()[-1], node.said()
    assert not [e for e in n.mm.events if e[1] == "mode"]
