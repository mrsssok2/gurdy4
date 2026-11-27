"""Walk-vs-fly on the lab4_air world: the route planner (World3D) fills LegInfo from the ground truth, decide()
chooses. Mission phrases are the test names. Run: .venv/bin/python -m pytest ros2_ws/src/gurdy4_modes/test"""
import copy
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ROOT = Path(__file__).resolve().parents[4]

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import decide  # noqa: E402
from gurdy4_modes.state import RobotState  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402

GT = ROOT / "docs/data/lab4_air/lab4_air_gt.json"
ON = dict(flight_enabled=True, auto_mode_choice=True)


@pytest.fixture(scope="module")
def world():
    cfg, _, rcfg = load_all()
    return World3D.from_gt(GT, cfg, speeds=rcfg["speeds"])


def go(world, start, goal, target=None, payload=0.0, user_pref=None, battery=100.0, home=None, **flags):
    cfg, f, rcfg = load_all(**flags)
    info, wp, fp = world.leg(start, goal, target, user_pref, home=home)
    d = decide(info, RobotState(battery_pct=battery, payload_kg=payload, grip_confirmed=True), cfg, f, rcfg)
    return d, info, wp, fp


def obj(world, name):
    o = world.object(name)
    return (o["x"], o["y"])


SPAWN = (0.0, 0.0)


def test_generated_files_up_to_date():
    r = subprocess.run([sys.executable, str(ROOT / "scripts/gen_world_lab4_air.py"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_world_facts(world):
    assert world.cap() == 1.5                                     # 2.5 m walls: min(1.5, 2.5 - 0.4)
    assert world.surface(4.4, 0.0)[0] == "hole"                   # the trench
    assert world.surface(4.5, 5.5)[:2] == ("platform", "shelf")
    assert all(o["mass"] <= 0.100 for o in world.gt["objects"] if o.get("pickable"))


# ------------------------------------------------------------------ flying is needed
def test_bring_me_the_can_on_the_shelf_flies(world):
    d, info, wp, fp = go(world, SPAWN, obj(world, "can_shelf"), "can_shelf", **ON)
    assert d.mode == "fly", d.reasons
    assert wp is None and info.walk_length_m is None               # the legs cannot climb a 1.0 m shelf
    assert fp.level >= 1.3 and d.cruise_alt_m >= 1.3                # shelf top + 0.3 m clearance, under the 1.5 m cap
    assert info.landing_clear                                       # lands over the can (straddle)


def test_can_without_auto_choice_asks_the_user(world):
    d, *_ = go(world, SPAWN, obj(world, "can_shelf"), "can_shelf", flight_enabled=True)
    assert d.mode is None and "say 'fly'" in d.reasons[0]
    d, *_ = go(world, SPAWN, obj(world, "can_shelf"), "can_shelf", user_pref="fly", flight_enabled=True)
    assert d.mode == "fly"


def test_can_back_from_the_shelf_needs_carry_in_flight(world):
    shelf = obj(world, "can_shelf")
    d, *_ = go(world, shelf, (0.6, 0.0), payload=0.060, **ON)
    assert d.mode is None and any("switched off" in r for r in d.reasons)    # honest: cannot bring it back
    d, *_ = go(world, shelf, (0.6, 0.0), payload=0.060, carry_in_flight=True, **ON)
    assert d.mode == "fly"


def test_bring_me_the_box_on_the_table_flies_round_the_person(world):
    d, info, wp, fp = go(world, SPAWN, obj(world, "box_table"), "box_table", **ON)
    assert d.mode == "fly" and wp is None
    assert fp.min_person_m >= 1.5                                    # never within 1.5 m of the mannequin
    assert "C-A" not in fp.doors                                     # door C-A is 1.17 m from the mannequin


def test_go_to_the_toolbox_past_the_trench_flies(world):
    d, info, wp, fp = go(world, SPAWN, obj(world, "toolbox_trench"), "toolbox_trench", **ON)
    assert d.mode == "fly" and wp is None and "no walkable path" in d.reasons[0]


def test_clutter_is_faster_to_fly_over_but_walked_on_energy(world):
    """Flying over the clutter is 4x faster (18 s vs 76 s) but costs ~2x the energy (1.16 vs 0.57 Wh): the time-only
    rule flies, the default energy-priced rule walks (changed 2026-11-27, design.md 8)."""
    from gurdy4_modes.config import with_changes
    barrel_front = (2.8, 4.85)                                       # 0.6 m standoff south of the red barrel
    d, info, wp, fp = go(world, (3.3, 0.0), barrel_front, **ON)
    assert wp is not None and fp is not None                         # walking IS possible (the east lane)
    assert wp.length > 1.3 * fp.length and fp.level == 0.6           # clutter tops 0.25 m: cleared at 0.6 m
    assert d.mode == "walk" and "battery" in d.reasons[0]
    cfg, f, rcfg = load_all(**ON)
    d0 = decide(info, RobotState(), with_changes(cfg, **{"decision.energy_s_per_wh": 0}), f, rcfg)
    assert d0.mode == "fly"


def test_shelf_at_44_percent_would_strand_the_robot(world):
    d, *_ = go(world, SPAWN, obj(world, "can_shelf"), "can_shelf", battery=44.0, home=SPAWN, **ON)
    assert d.mode is None and any("stranded" in r for r in d.reasons)


# ------------------------------------------------------------------ walking is right
def test_go_to_room_b_walks(world):
    d, info, wp, fp = go(world, SPAWN, tuple(world.gt["room_goals"]["room B"]), **ON)
    assert d.mode == "walk" and wp.length < 4.5


def test_go_to_room_c_walks_flying_would_pass_the_person(world):
    d, info, wp, fp = go(world, SPAWN, tuple(world.gt["room_goals"]["room C"]), **ON)
    assert d.mode == "walk"
    assert "C-A" in wp.doors and wp.min_person_m >= 1.0              # walking passes the mannequin at >= 1.0 m
    assert fp.length > 2 * wp.length                                 # flying must go round via B and D


def test_defaults_never_fly(world):
    d, *_ = go(world, (3.3, 0.0), (2.8, 4.85))
    assert d.mode == "walk"
    d, *_ = go(world, SPAWN, obj(world, "can_shelf"), "can_shelf")
    assert d.mode is None                                            # flag off: refused honestly, never flown


# ------------------------------------------------------------------ refusals
def test_toolbox_with_room_b_avoided_is_refused(world):
    d, *_ = go(world.with_avoid({"room B"}), SPAWN, obj(world, "toolbox_trench"), "toolbox_trench", **ON)
    assert d.mode is None and "never entered or flown over" in d.reasons[0]


def test_room_d_avoiding_room_b_refused_with_both_reasons(world):
    # walking: clutter blocks door D-C; flying: door C-A is too close to the mannequin
    d, info, wp, fp = go(world.with_avoid({"room B"}), SPAWN, tuple(world.gt["room_goals"]["room D"]), **ON)
    assert d.mode is None and wp is None and fp is None
    assert any("cannot walk" in r for r in d.reasons) and any("cannot fly" in r for r in d.reasons)


def test_low_walls_make_the_shelf_unreachable(world):
    gt = copy.deepcopy(world.gt)
    gt["ceiling_m"] = 1.0                                            # lab4's 1.0 m walls: cap 0.6 m
    low = World3D(gt, world.cfg, speeds=world.speeds)
    d, *_ = go(low, SPAWN, obj(world, "can_shelf"), "can_shelf", **ON)
    assert d.mode is None and any("altitude limit" in r for r in d.reasons)


@pytest.mark.parametrize("pt, why", [((4.4, 0.0), "trench"), ((3.5, 3.5), "clutter"), ((-0.5, 1.0), "person"),
                                     ((4.1, 5.5), "edge"), ((1.95, 0.0), "wall")])
def test_landing_spots_that_are_not_clear(world, pt, why):
    ok, reason = world.landing_clear(*pt)
    assert not ok, (pt, why)


def test_landing_spots_that_are_clear(world):
    assert world.landing_clear(4.5, 5.5, target="can_shelf")[0]     # shelf top, over the can
    assert world.landing_clear(0.6, 4.6, target="box_table")[0]     # table top, over the box
    assert world.landing_clear(5.5, 2.5)[0]                         # room D lane
    assert not world.landing_clear(4.5, 5.5)[0]                     # the can is in the way unless it is the target
