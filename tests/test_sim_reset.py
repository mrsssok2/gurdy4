"""Reset harness on FakeGz (seconds): the cheapest reset that verifies is used, failures escalate, nothing relaunches,
start states (standing on floor / shelf, hovering, holding) are set up in a safe order and verified by read-back."""
import json
import math
from pathlib import Path

import pytest

from gurdy4_core.sim_reset import STAND_Z, TARGET_S, EpisodeSpec, Level, ResetHarness
from gurdy4_core.sim_reset_fake import FakeClock, FakeGz

ROOT = Path(__file__).resolve().parents[1]
GT = json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())


def surface(x, y):
    for p in GT["platforms"]:
        a, b, c, d = p["rect"]
        if a <= x <= c and b <= y <= d:
            return p["top"]
    return 0.0


def objects():
    """Initial poses of the pickable objects from the ground truth (centre z)."""
    return {o["name"]: (o["x"], o["y"], (o["z0"] + o["top"]) / 2, 0.0) for o in GT["objects"] if o.get("pickable")}


def make(sensors=()):
    clock = FakeClock()
    be = FakeGz(objects(), surfaces=surface, session_sensors=sensors, clock=clock)
    hooked = []
    h = ResetHarness(be, hooks=[hooked.append], clock=clock)
    return h, be, hooked


def test_clean_episode_is_a_teleport_within_target():
    h, be, hooked = make()
    r = h.prepare(EpisodeSpec("e1", x=3.3, y=0.0, yaw=1.57))
    assert r.ok and r.level == Level.TELEPORT and r.within_target, r
    assert [k for k, *_ in be.calls].count("reset_models") == 0 and hooked and hooked[0].name == "e1"
    assert abs(be.get_pose("gurdy4")[2] - STAND_Z) < 1e-9


def test_standing_on_the_shelf_uses_the_surface_height():
    h, be, _ = make()
    r = h.prepare(EpisodeSpec("on_shelf", x=4.5, y=5.3, surface_z=1.0))
    assert r.ok and abs(be.get_pose("gurdy4")[2] - (1.0 + STAND_Z)) < 0.03


def test_fallen_robot_with_a_live_leg_controller_is_a_teleport():
    """set_pose stands the body upright and the leg controller re-commands the pose: no model reset needed.
    (Assumption for S2: gz set_pose on a tipped robot is stable while paused; verify on the first Gazebo day.)"""
    h, be, _ = make()
    be.fallen()                                     # tipped over, joints bent
    r = h.prepare(EpisodeSpec("after_fall"))
    assert r.ok and r.level == Level.TELEPORT, r.tried


def test_dead_leg_controller_escalates_to_respawn():
    h, be, _ = make()
    be.fallen()
    be.jam_legs = True                              # joints stay bent until the controller is respawned
    r = h.prepare(EpisodeSpec("dead_controller"))
    assert r.ok and r.level == Level.RESPAWN, r.tried
    assert [t[0] for t in r.tried] == ["teleport", "model_reset", "respawn"]
    assert r.tried[0][3] == "leg joints off the requested pose"


def test_knocked_unlisted_object_needs_model_reset():
    h, be, _ = make()
    be.knock("cone_a")
    r = h.prepare(EpisodeSpec("knocked"))
    assert r.ok and r.level == Level.MODEL_RESET and "cone_a" in r.tried[0][3]


def test_listed_object_override_is_a_teleport():
    h, be, _ = make()
    be.knock("cone_a")
    r = h.prepare(EpisodeSpec("moved", objects={"cone_a": (1.5, -1.0, 0.05, 0.0)}))
    assert r.ok and r.level == Level.TELEPORT


def test_set_pose_failures_escalate_then_report_relaunch_without_doing_it():
    h, be, _ = make()
    be.fail_set_pose = 10 ** 6
    r = h.prepare(EpisodeSpec("broken"))
    assert not r.ok and r.level == Level.RELAUNCH and "respawn did not verify" in r.needs_relaunch
    assert h.summary()["relaunch_needed"] == 1


def test_hover_start_enables_flight_before_physics_runs():
    h, be, _ = make()
    r = h.prepare(EpisodeSpec("hover", x=5.5, y=2.5, start="hovering", hover_alt=1.0))
    assert r.ok and abs(be.get_pose("gurdy4")[2] - (STAND_Z + 1.0)) < 0.05
    kinds = [c[0] for c in be.calls]
    i_pose = max(i for i, c in enumerate(be.calls) if c[:2] == ("set_pose", "gurdy4"))
    i_fly = max(i for i, c in enumerate(be.calls) if c == ("flight", True))
    i_unpause = max(i for i, c in enumerate(be.calls) if c == ("pause", False))
    assert i_pose < i_fly < i_unpause, kinds


def test_hover_start_without_flight_would_fall():
    """Sanity of the fake: un-paused at 1 m without the controller, the robot drops and tips (what the order prevents)."""
    _, be, _ = make()
    be.set_pose("gurdy4", 0, 0, STAND_Z + 1.0, 0)
    be.step(0.5)
    assert be.get_pose("gurdy4")[3] > 1.0


def test_holding_start_puts_the_object_in_the_claw():
    h, be, _ = make()
    r = h.prepare(EpisodeSpec("holding_can", x=0.6, y=0.0, start="holding", hold="can_shelf"))
    assert r.ok, r.tried
    assert be.held == "can_shelf" and be.claw_closed


def test_sensor_mismatch_is_reported_not_hidden():
    h, be, _ = make(sensors=("lidar",))
    r = h.prepare(EpisodeSpec("needs_cam", sensors=("cameras",)))
    assert not r.ok and "cameras" in r.needs_relaunch and not be.calls


def test_dev_set_overhead_summary():
    """10 dev episodes, 2 of them dirty: mean overhead stays far below one relaunch (estimated 40-60 s)."""
    h, be, _ = make()
    for i in range(10):
        if i == 3:
            be.knock("box_table", 0.2)
        if i == 7:
            be.fallen()
        h.prepare(EpisodeSpec(f"dev{i}", x=0.2 * i, y=0.0))
    s = h.summary()
    assert s["ok"] == 10 and s["relaunch_needed"] == 0 and s["over_target"] == 0
    assert s["mean_wall_s"] < 2.0, s
    assert s["by_level"].get("model_reset", 0) >= 1


def test_timing_targets_are_ordered():
    assert TARGET_S["teleport"] < TARGET_S["model_reset"] < TARGET_S["respawn"]


def test_report_log_is_jsonl(tmp_path):
    clock = FakeClock()
    be = FakeGz(objects(), surfaces=surface, clock=clock)
    log = tmp_path / "resets.jsonl"
    h = ResetHarness(be, clock=clock, log_path=log)
    h.prepare(EpisodeSpec("a"))
    h.prepare(EpisodeSpec("b"))
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert [r["episode"] for r in rows] == ["a", "b"] and all(r["ok"] for r in rows)
    assert math.isfinite(rows[0]["wall_s"])
