"""Mode state machine: the transition table, EVERY (mode x request) pair, a random fuzz, and the takeoff leg gate.
Mock robot, seconds. Spec = design.md 6 + state.TRANSITIONS."""
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockRobot, MockWorld  # noqa: E402
from gurdy4_modes.state import AIRBORNE, FLAG_TRANSITIONS, TRANSITIONS, Code, Mode  # noqa: E402

M = Mode


def make(carry=False, battery=100.0, **extra):
    cfg, flags, rcfg = load_all(flight_enabled=True, carry_in_flight=carry, **extra)
    robot = MockRobot(rcfg, battery_pct=battery)
    mm = ModeManager(robot, MockWorld(), cfg, flags, rcfg)
    mm.run(1.5)
    return mm, robot


def to_mode(name):
    """Bring a fresh manager into a given mode through legal requests only."""
    mm, r = make()
    if name == "STANDING":
        pass
    elif name == "WALKING":
        assert mm.walk(0.05, 0.0)
        mm.run(0.2)
    elif name == "TAKEOFF_LEGS":
        assert mm.takeoff(0.6) and mm.takeoff_stage == "legs"
    elif name == "TAKEOFF_CLIMB":
        assert mm.takeoff(0.6)
        assert mm.run(5, until=lambda m: m.takeoff_stage == "climb" and r.s.vz > 0.2)
    elif name == "FLYING":
        assert mm.takeoff(0.6) and mm.run(20, until=lambda m: m.mode == M.FLYING)
        mm.run(1.0)
    elif name == "LANDING":
        assert mm.takeoff(0.6) and mm.run(20, until=lambda m: m.mode == M.FLYING)
        mm.run(1.0)
        assert mm.land()
        mm.run(0.2)
    elif name == "EMERGENCY_LAND":
        assert mm.takeoff(0.6) and mm.run(20, until=lambda m: m.mode == M.FLYING)
        mm.estop()
    elif name == "STOPPED":
        mm.estop()
    return mm, r


REQ = {
    "walk": lambda m: m.walk(0.05, 0.0), "stop": lambda m: m.stop(), "takeoff": lambda m: m.takeoff(0.6),
    "fly_to": lambda m: m.fly_to(1.0, 0.0, 0.6), "land": lambda m: m.land(), "estop": lambda m: m.estop(),
    "reset": lambda m: m.reset(), "abort": lambda m: m.abort(),
}
X = None   # refused (mode unchanged)
# expected mode right after the request; X = refused with a code
MATRIX = {
    "STANDING":       dict(walk=M.WALKING, stop=M.STANDING, takeoff=M.TAKEOFF, fly_to=X, land=X, estop=M.STOPPED, reset=M.STANDING, abort=M.STANDING),
    "WALKING":        dict(walk=M.WALKING, stop=M.STANDING, takeoff=X, fly_to=X, land=X, estop=M.STOPPED, reset=M.WALKING, abort=M.STANDING),
    "TAKEOFF_LEGS":   dict(walk=X, stop=M.STANDING, takeoff=X, fly_to=X, land=M.STANDING, estop=M.STOPPED, reset=M.TAKEOFF, abort=M.STANDING),
    "TAKEOFF_CLIMB":  dict(walk=X, stop=M.FLYING, takeoff=X, fly_to=X, land=X, estop=M.EMERGENCY_LAND, reset=M.TAKEOFF, abort=M.EMERGENCY_LAND),
    "FLYING":         dict(walk=X, stop=M.FLYING, takeoff=X, fly_to=M.FLYING, land=M.LANDING, estop=M.EMERGENCY_LAND, reset=M.FLYING, abort=M.EMERGENCY_LAND),
    "LANDING":        dict(walk=X, stop=M.LANDING, takeoff=X, fly_to=X, land=X, estop=M.EMERGENCY_LAND, reset=M.LANDING, abort=M.EMERGENCY_LAND),
    "EMERGENCY_LAND": dict(walk=X, stop=M.EMERGENCY_LAND, takeoff=X, fly_to=X, land=X, estop=M.EMERGENCY_LAND, reset=M.EMERGENCY_LAND, abort=M.EMERGENCY_LAND),
    "STOPPED":        dict(walk=X, stop=M.STOPPED, takeoff=X, fly_to=X, land=X, estop=M.STOPPED, reset=M.STANDING, abort=M.STOPPED),
}


def test_table_covers_every_mode():
    assert set(TRANSITIONS) == set(Mode)
    for a in AIRBORNE:
        assert Mode.STOPPED not in TRANSITIONS[a] and Mode.WALKING not in TRANSITIONS[a]   # no motor cut, no walk
    assert TRANSITIONS[Mode.WALKING] == {Mode.STANDING, Mode.STOPPED}                     # stop before takeoff


@pytest.mark.parametrize("a", list(Mode))
@pytest.mark.parametrize("b", list(Mode))
def test_set_refuses_every_illegal_pair(a, b):
    mm, _ = make()
    mm.mode = a
    ok = mm._set(b, "forced")
    if a == b or b in TRANSITIONS[a]:
        assert ok and mm.mode == b
    else:
        assert not ok and mm.mode == a and mm.events[-1][1] == "illegal"


@pytest.mark.parametrize("a", list(Mode))
@pytest.mark.parametrize("b", list(Mode))
def test_flagged_transitions_are_legal_only_with_their_flag(a, b):
    """user decision 2026-12-02: LANDING -> FLYING (landing_abort_hover). With the flag on exactly the table + that pair
    are legal; the airborne safety properties (no motor cut, no walk in the air) hold either way."""
    for flag_on in (False, True):
        mm, _ = make(**({"landing_abort_hover": True} if flag_on else {}))
        mm.mode = a
        ok = mm._set(b, "forced")
        legal = a == b or b in TRANSITIONS[a] or (flag_on and FLAG_TRANSITIONS.get((a, b)) == "landing_abort_hover")
        assert ok == legal, (a, b, flag_on)
    for (x, y) in FLAG_TRANSITIONS:
        assert x in AIRBORNE and y in AIRBORNE                       # never a motor cut / ground mode from the air


@pytest.mark.parametrize("start", list(MATRIX))
@pytest.mark.parametrize("req", list(REQ))
def test_every_request_in_every_mode(start, req):
    mm, r = to_mode(start)
    before = mm.mode
    res = REQ[req](mm)
    want = MATRIX[start][req]
    if want is X:
        assert not res and mm.mode == before and isinstance(res.code, Code), (start, req, res)
    else:
        assert res and mm.mode == want, (start, req, mm.mode, res.reason)
    assert not [e for e in mm.events if e[1] == "illegal"]


def test_takeoff_from_legs_stage_never_armed_the_motors():
    for req in ("stop", "land", "estop", "abort"):
        mm, r = to_mode("TAKEOFF_LEGS")
        REQ[req](mm)
        assert "arm" not in r.log and not r.s.armed


def test_random_requests_never_leave_the_table_or_cut_motors_in_the_air():
    rng = random.Random(4)
    names = list(REQ)
    for _ in range(60):
        mm, r = make(battery=rng.choice([100.0, 45.0, 32.0]))
        for _ in range(30):
            REQ[rng.choice(names)](mm)
            for _ in range(rng.randint(1, 30)):
                r.step(0.05)
                mm.tick(0.05)
                assert r.s.z <= 0.02 or r.s.armed, "motors off in the air"
        assert not [e for e in mm.events if e[1] == "illegal"], [e for e in mm.events if e[1] == "illegal"][:3]
        for _, kind, text in mm.events:
            if kind == "mode":
                a, b = text.split(" (")[0].split(" -> ")
                assert Mode(b) in TRANSITIONS[Mode(a)]


# ------------------------------------------------------------------ leg gate before takeoff
def test_motors_arm_only_after_legs_reach_the_landing_pose():
    mm, r = make()
    assert r.s.leg_pose == "stand"
    assert mm.takeoff(0.6)
    assert not r.s.armed and r.s.legs_moving
    mm.run(r.leg_move_s * 0.8)
    assert not r.s.armed and mm.takeoff_stage == "legs"
    assert mm.run(1.0, until=lambda m: r.s.armed)
    assert r.s.leg_pose == "land" and not r.s.legs_moving
    assert r.log.index("legs land") < r.log.index("arm")
    assert mm.run(20, until=lambda m: m.mode == M.FLYING)


def test_legs_that_never_arrive_cancel_the_takeoff():
    mm, r = make()
    r.leg_fault = True
    assert mm.takeoff(0.6)
    assert mm.run(5, until=lambda m: m.mode == M.STANDING)
    assert not r.s.armed and "arm" not in r.log and "legs did not reach" in mm.events[-1][2]


def test_stance_lost_while_moving_legs_cancels():
    mm, r = make()
    assert mm.takeoff(0.6)
    mm.run(0.3)
    r.s.roll = 0.2                                               # 11 deg: a foot slipped during the pose change
    assert mm.run(2, until=lambda m: m.mode == M.STANDING)
    assert not r.s.armed and "stance lost" in mm.events[-1][2]


def test_takeoff_with_object_within_limit_needs_flag_and_grip():
    mm, r = make(carry=True)
    r.s.payload_kg, r.s.grip_confirmed = 0.08, False
    assert mm.takeoff(0.6).code == Code.GRIP_UNCONFIRMED
    r.s.grip_confirmed = True
    assert mm.takeoff(0.6)
    mm2, r2 = make(carry=True)
    r2.s.payload_kg, r2.s.grip_confirmed = 0.12, True
    assert mm2.takeoff(0.6).code == Code.PAYLOAD_OVER_LIMIT
