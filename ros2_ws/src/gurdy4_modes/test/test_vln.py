"""Gurdy 4.0 VLN (flag vln) on the lab4_air world: Gurdy 3.0's validator + grounding (vendored), then walk / fly per leg,
altitude, "fly over X", "land near X" and honest refusals. Fake robot only (MockRobot + ModeManager): NOT RUN in Gazebo,
no LLM model run (a fake LLM checks the model path)."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ROOT = Path(__file__).resolve().parents[4]

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.missions import Ctx  # noqa: E402
from gurdy4_modes.mock import MockRobot, MockWorld, Obstacle  # noqa: E402
from gurdy4_modes.state import RobotState  # noqa: E402
from gurdy4_modes.vln import VLN4Planner, air_said, normalise, vln_mission  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402

GT = ROOT / "docs/data/lab4_air/lab4_air_gt.json"
ON = dict(vln=True, flight_enabled=True, auto_mode_choice=True)


@pytest.fixture(scope="module")
def w3():
    cfg, _, rcfg = load_all()
    return World3D.from_gt(GT, cfg, speeds=rcfg["speeds"])


def planner(w3, llm=None, **flags):
    cfg, f, rcfg = load_all(**{**ON, **flags})
    return VLN4Planner(w3, cfg, f, rcfg, llm=llm)


def plan(w3, text, battery=100.0, xy=(0.0, 0.0), llm=None, **flags):
    return planner(w3, llm, **flags).plan(text, RobotState(x=xy[0], y=xy[1], battery_pct=battery))


def obj(w3, name):
    o = w3.object(name)
    return o["x"], o["y"]


# ------------------------------------------------------------------ the user's words
def test_air_words():
    s = air_said("fly over the blue barrel at 120 cm and land near the red box")
    assert s.mode == "fly" and s.overs == [{"class": "barrel", "color": "blue"}] and s.land and abs(s.altitude_m - 1.2) < 1e-9
    assert air_said("walk into the kitchen").mode == "walk"
    assert air_said("go into the kitchen, don't fly").mode == "walk"
    assert air_said("go into the kitchen").mode is None
    assert air_said("walk over the barrel").contradiction
    assert normalise("fly over the blue barrel and land near the red box") == "go past the blue barrel and stop near the red box"


# ------------------------------------------------------------------ walk vs fly per leg (energy-aware decision)
def test_two_walking_legs_with_energy_reasons(w3):
    p = plan(w3, "go past the blue barrel and stop near the red barrel")
    assert p.ok and [b.mode for b in p.blocks] == ["walk", "walk"]
    assert "battery" in p.blocks[0].decision.reasons[0]          # flying priced out by energy, not refused
    assert p.blocks[1].battery_before_pct == p.blocks[0].battery_after_pct   # battery projected leg to leg


def test_fly_over_and_land_near(w3):
    p = plan(w3, "fly over the blue barrel and land near the red barrel")
    assert p.ok and len(p.blocks) == 1, p.reply
    b = p.blocks[0]
    assert b.mode == "fly" and b.forced_fly
    bx, by = obj(w3, "blue_barrel")
    assert (b.points[0]["x"], b.points[0]["y"]) == (bx, by) and b.points[0]["end"] == "air"
    assert abs(b.alt_m - (0.9 + 0.3)) < 1e-9                        # barrel top + obstacle clearance
    lx, ly = b.points[-1]["x"], b.points[-1]["y"]
    assert w3.landing_clear(lx, ly)[0] and math.dist((lx, ly), obj(w3, "red_barrel")) <= 1.5
    assert b.battery_after_pct >= 30


def test_walking_impossible_flies_only_when_asked_or_auto(w3):
    # the mini toolbox is across the trench in room B: no walking path
    assert plan(w3, "fly to the toolbox").blocks[0].mode == "fly"
    p = plan(w3, "go to the toolbox")                                 # automatic choice on: it flies, to a clear spot
    assert p.ok and p.blocks[0].mode == "fly" and "walking is impossible" in p.blocks[0].decision.reasons[0]
    end = p.blocks[0].points[-1]
    assert w3.landing_clear(end["x"], end["y"])[0] and math.dist((end["x"], end["y"]), obj(w3, "toolbox_trench")) <= 1.5
    p = plan(w3, "go to the toolbox", auto_mode_choice=False)       # off: it never flies unasked
    assert p.code == "REFUSED" and "say 'fly' to confirm" in p.reply


def test_avoided_room_is_never_flown_over(w3):
    p = plan(w3, "fly into the kitchen, avoid room C")
    assert p.ok and p.blocks[0].mode == "fly", p.reply
    for path in p.blocks[0].paths:
        assert all(w3.room_of(x, y) != "room C" for x, y in path.points)


def test_avoiding_room_b_leaves_no_way_into_the_kitchen(w3):
    """Via room C only: the A-C door is 1.17 m from the mannequin (no flying within 1.5 m) and the clutter field blocks the
    walk through the D-C door. Refused with both reasons; nothing is relaxed."""
    p = plan(w3, "fly into the kitchen, avoid room B")
    assert p.code == "REFUSED" and "cannot walk" in p.reply and "cannot fly" in p.reply


def test_start_room_avoided_is_left(w3):
    p = plan(w3, "go into room B, avoid room A")
    assert p.ok and p.blocks[0].mode == "walk", p.reply


# ------------------------------------------------------------------ altitude
def test_spoken_altitude(w3):
    p = plan(w3, "fly into the kitchen at 1.2 m")
    assert p.ok and p.blocks[0].alt_m == pytest.approx(1.2)
    p = plan(w3, "fly into the kitchen at 2 m")
    assert p.code == "ALTITUDE_CAP" and "1.50 m" in p.reply and not p.blocks
    p = plan(w3, "fly over the blue barrel at 1.0 m and land in room D")
    assert p.code == "TOO_LOW" and "1.20 m" in p.reply                # never raised silently
    p = plan(w3, "fly over the blue barrel at 130 cm and land in room D")
    assert p.ok and p.blocks[0].alt_m == pytest.approx(1.3)


# ------------------------------------------------------------------ honest refusals
def test_not_enough_battery_to_fly(w3):
    p = plan(w3, "fly over the blue barrel and land near the red barrel", battery=35.0)
    assert not p.ok and p.code == "REFUSED" and "below the 40 % needed to take off" in p.reply


def test_battery_projected_to_the_flying_leg(w3):
    """41 %: a flight from the start is fine, but after walking to the kitchen the battery is under the takeoff minimum."""
    assert plan(w3, "land near the yellow box", battery=41.0).ok
    p = plan(w3, "go into the kitchen and then land near the yellow box", battery=41.0)
    assert not p.ok and p.code == "REFUSED" and "take off" in p.reply


def test_flight_switched_off(w3):
    p = plan(w3, "fly over the blue barrel and land near the red barrel", flight_enabled=False)
    assert p.code == "REFUSED" and "flight is switched off" in p.reply


def test_people(w3):
    assert plan(w3, "fly over the mannequin and land in room C").code == "PERSON"
    assert plan(w3, "land near the mannequin").code == "PERSON"


def test_unknown_landmark_and_gurdy3_answers(w3):
    p = plan(w3, "fly to the shelf")
    assert p.code == "UNKNOWN_LANDMARK" and "shelf" in p.reply and not p.blocks
    assert plan(w3, "go to the red box").code == "AMBIGUOUS"            # red_box (room A) and the small red box (room C)
    assert plan(w3, "land near the red box in room A").ok
    assert plan(w3, "go to the green barrel").code == "LANDMARK_NOT_FOUND"
    assert plan(w3, "go into room E").code == "UNKNOWN_ROOM"


def test_contradiction_flag_and_not_nav(w3):
    assert plan(w3, "walk over the blue barrel and land in room D").code == "CONTRADICTION"
    assert plan(w3, "go into the kitchen", vln=False).code == "FLAG_OFF"
    assert plan(w3, "what time is it?") is None


# ------------------------------------------------------------------ the model path (fake LLM)
GOOD = {"kind": "go", "steps": [{"action": "pass", "target": {"object": {"class": "barrel", "color": "blue"}}, "over": True},
                                {"action": "stop", "target": {"object": {"class": "barrel", "color": "red"}}, "land": True}],
        "avoid": [], "air": {"mode": "fly", "altitude_m": None}}
TEXT = "fly over the blue barrel and land near the red barrel"


def _llm(reply):
    calls = []

    def f(system, user):
        calls.append((system, user))
        if isinstance(reply, Exception):
            raise reply
        return reply if isinstance(reply, str) else json.dumps(reply)
    f.calls = calls
    return f


def test_llm_plan_accepted(w3):
    llm = _llm(GOOD)
    pl = planner(w3, llm)
    p = pl.plan(TEXT, RobotState())
    assert p.ok and p.source == "llm" and pl.llm_rejected == 0
    assert '"over": true' in llm.calls[0][0] and json.dumps(TEXT) in llm.calls[0][1]


@pytest.mark.parametrize("bad", [
    {**GOOD, "air": {"mode": "fly", "altitude_m": 1.4}},                                         # invented altitude
    {**GOOD, "steps": [GOOD["steps"][0], {**GOOD["steps"][1], "land": False}]},                 # bad type
    {**GOOD, "steps": [{k: v for k, v in GOOD["steps"][0].items() if k != "over"}, GOOD["steps"][1]]},   # dropped "over"
    {**GOOD, "air": {"mode": "fly", "speed": 2}},                                               # unknown key
    {**GOOD, "steps": [GOOD["steps"][0], {k: v for k, v in GOOD["steps"][1].items() if k != "land"}]},   # dropped "land"
    "not json", RuntimeError("server down")])
def test_llm_bad_plans_fall_back_to_keywords(w3, bad):
    pl = planner(w3, _llm(bad))
    p = pl.plan(TEXT, RobotState())
    assert p.ok and p.source == "keyword"


def test_llm_cannot_add_flying(w3):
    added = {"kind": "go", "steps": [{"action": "enter", "target": {"room": "room D"}, "land": True}], "avoid": [],
             "air": {"mode": "fly", "altitude_m": None}}
    pl = planner(w3, _llm(added))
    p = pl.plan("go into the kitchen", RobotState())
    assert p.ok and p.source == "keyword" and pl.llm_rejected == 1 and p.blocks[0].mode == "walk"


# ------------------------------------------------------------------ execution on the fake robot
def mock_world(w3):
    gt = w3.gt
    obs = [Obstacle(o["x"], o["y"], o["footprint"].get("r") or max(o["footprint"]["size"]) / 2, o["top"], o["name"])
           for o in gt["objects"] if o.get("z0", 0.0) < 0.01]
    obs += [Obstacle((p["rect"][0] + p["rect"][2]) / 2, (p["rect"][1] + p["rect"][3]) / 2,
                     max(p["rect"][2] - p["rect"][0], p["rect"][3] - p["rect"][1]) / 2, p["top"], p["name"]) for p in gt["platforms"]]
    return MockWorld(rooms={k: tuple(v) for k, v in gt["rooms"].items()}, ceiling_m=gt["ceiling_m"], obstacles=obs,
                     people=[(p["x"], p["y"]) for p in gt["people"]])


def execute(w3, text, battery=100.0, drain_to=None, seconds=300.0, dt=0.05):
    cfg, f, rcfg = load_all(**ON)
    r = MockRobot(rcfg, battery_pct=battery)
    mm = ModeManager(r, mock_world(w3), cfg, f, rcfg)
    mm.run(1.5)
    p = VLN4Planner(w3, cfg, f, rcfg).plan(text, r.state())
    assert p.ok, p.reply
    if drain_to is not None:
        r.s.battery_pct = drain_to
    m = vln_mission(Ctx(mm), p)
    track = []
    assert m.start() or m.finished
    for _ in range(int(seconds / dt)):
        r.step(dt)
        mm.tick(dt)
        m.tick(dt)
        track.append((r.s.x, r.s.y, r.s.z))
        if m.finished:
            break
    return p, m, r, mm, track


def test_fake_robot_flies_over_the_barrel_and_lands_near_the_other(w3):
    p, m, r, mm, track = execute(w3, TEXT)
    assert m.status == "done", (m.reason, m.log[-6:])
    bx, by = obj(w3, "blue_barrel")
    over = [z for x, y, z in track if math.hypot(x - bx, y - by) < 0.2]
    assert over and min(over) >= 1.2 - 0.1                          # above the barrel top + clearance (mock tracking)
    lx, ly = p.blocks[0].points[-1]["x"], p.blocks[0].points[-1]["y"]
    assert math.hypot(r.s.x - lx, r.s.y - ly) < 0.15 and r.s.z == 0.0 and not r.s.armed
    assert r.log.count("arm") == 1                                  # one flight: no landing on top of the barrel


def test_fake_robot_walks_a_walking_route(w3):
    p, m, r, mm, _ = execute(w3, "go past the blue barrel and stop near the red barrel", seconds=600.0)
    assert m.status == "done", (m.reason, m.log[-6:])
    assert "arm" not in r.log and [d.mode for d in m.decisions] == ["walk", "walk"]


def test_fake_robot_redecides_with_the_battery_at_the_block(w3):
    """Planned at 100 %, the battery is at 35 % when the mission starts: the flight is refused on the ground."""
    p, m, r, mm, _ = execute(w3, TEXT, drain_to=35.0)
    assert m.status == "failed" and "take off" in m.reason and "arm" not in r.log
