"""Walk-vs-fly decision (pure function). Run: .venv/bin/python -m pytest ros2_ws/src/gurdy4_modes/test"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import LegInfo, decide  # noqa: E402
from gurdy4_modes.state import RobotState, hover_power_w  # noqa: E402

ON = dict(flight_enabled=True, auto_mode_choice=True)


def run(leg, battery=100.0, payload=0.0, grip=True, **flags):
    cfg, f, rcfg = load_all(**flags)
    return decide(leg, RobotState(battery_pct=battery, payload_kg=payload, grip_confirmed=grip), cfg, f, rcfg)


def open_leg(walk=8.0, fly=6.0, **kw):
    """Room A -> room D in lab4 style: walking goes round via B (8 m), flying 6 m through the doors."""
    return LegInfo(walk_length_m=walk, fly_length_m=fly, **kw)


def test_defaults_always_walk():
    d = run(open_leg())
    assert d.mode == "walk" and "flight is switched off" in d.fly_blockers


def test_long_leg_is_flown_when_auto_choice_on():
    d = run(open_leg(walk=8.0, fly=6.0), **ON)
    assert d.mode == "fly", d.reasons
    assert d.fly_s < d.walk_s


def test_short_leg_is_walked():
    d = run(open_leg(walk=2.0, fly=2.0), **ON)
    assert d.mode == "walk" and "too short" in d.reasons[0]


def test_equal_time_is_walked():
    # walking 3.5 m = 35 s; flying 3.5 m = ~4 s + 12.7 s takeoff/landing + 20 s penalty -> not a 25 % gain
    d = run(open_leg(walk=3.5, fly=3.5), **ON)
    assert d.mode == "walk", d.reasons


def test_blocked_walk_fly_over_boxes():
    d = run(open_leg(walk=None, fly=4.0, fly_obstacle_top_m=0.25), **ON)
    assert d.mode == "fly" and math.isclose(d.cruise_alt_m, 0.6)


def test_blocked_walk_without_auto_choice_asks_user():
    d = run(open_leg(walk=None, fly=4.0), flight_enabled=True)
    assert d.mode is None and "say 'fly'" in d.reasons[0]


def test_step_too_high_to_walk():
    d = run(open_leg(walk=3.0, fly=3.0, walk_max_step_m=0.12), **ON)
    assert d.mode == "fly" and "step" in d.reasons[0]


def test_obstacle_too_tall_to_fly_over_in_lab4():
    # wall tops 1.0 m - 0.4 margin = 0.6 m cap; a 0.5 m object needs 0.8 m
    d = run(open_leg(walk=None, fly=4.0, fly_obstacle_top_m=0.5, fly_ceiling_m=1.0), **ON)
    assert d.mode is None and any("altitude limit" in r for r in d.reasons)


def test_narrow_space_is_walked():
    d = run(open_leg(walk=10.0, fly=6.0, fly_min_width_m=0.7), **ON)
    assert d.mode == "walk" and any("too narrow to fly" in b for b in d.fly_blockers)


def test_narrow_for_both_refused():
    d = run(open_leg(walk=10.0, fly=6.0, walk_min_width_m=0.4, fly_min_width_m=0.4), **ON)
    assert d.mode is None


def test_people_on_the_flight_path_walk():
    d = run(open_leg(walk=10.0, fly=6.0, fly_min_person_dist_m=0.8), **ON)
    assert d.mode == "walk" and any("person" in b for b in d.fly_blockers)


def test_user_fly_request_overruled_near_people_with_reason():
    d = run(open_leg(walk=10.0, fly=6.0, fly_min_person_dist_m=0.8, user_pref="fly"), flight_enabled=True)
    assert d.mode == "walk" and "you asked me to fly, but" in d.reasons[0] and "person" in d.reasons[0]


def test_user_walk_request_honoured():
    d = run(open_leg(walk=10.0, fly=6.0, user_pref="walk"), **ON)
    assert d.mode == "walk"


def test_low_battery_walks():
    d = run(open_leg(walk=10.0, fly=6.0), battery=38.0, **ON)
    assert d.mode == "walk" and any("below the 40 %" in b for b in d.fly_blockers)


def test_flight_reserve_blocks_long_flight():
    # 45 % battery: takeoff allowed, but a 60 m flight (~75 s + 13 s) costs ~16 % -> ends under the 30 % reserve
    d = run(open_leg(walk=80.0, fly=60.0), battery=45.0, **ON)
    assert d.mode == "walk" and any("reserve" in b for b in d.fly_blockers)


@pytest.mark.parametrize("payload, carry, expect", [
    (0.12, True, "over the 100 g flight limit"),
    (0.06, False, "switched off"),
])
def test_payload_rules(payload, carry, expect):
    d = run(open_leg(walk=10.0, fly=6.0), payload=payload, carry_in_flight=carry, **ON)
    assert d.mode == "walk" and any(expect in b for b in d.fly_blockers)


def test_light_payload_can_fly_when_enabled():
    d = run(open_leg(walk=10.0, fly=6.0), payload=0.06, carry_in_flight=True, **ON)
    assert d.mode == "fly"


def test_avoided_room_refuses_both():
    d = run(open_leg(via_avoided_room=True), **ON)
    assert d.mode is None and "never entered or flown over" in d.reasons[0]


def test_unclear_landing_spot():
    d = run(open_leg(walk=None, fly=5.0, landing_clear=False), **ON)
    assert d.mode is None


def test_hover_model_matches_budget_module():
    from gurdy4_core.robot import budget
    _, _, rcfg = load_all()
    b = budget(rcfg)
    assert math.isclose(hover_power_w(rcfg, 0.1), b.hover_w_payload, rel_tol=1e-9)
