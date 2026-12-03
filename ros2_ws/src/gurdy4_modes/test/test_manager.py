"""Mode manager on the mock robot (seconds). Run: .venv/bin/python -m pytest ros2_ws/src/gurdy4_modes/test"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from gurdy4_modes.config import load_all, with_changes  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockRobot, MockWorld, Obstacle  # noqa: E402
from gurdy4_modes.state import Code, Mode  # noqa: E402


def make(flight=True, battery=100.0, world=None, carry=False, x=0.0, y=0.0, settle=True, **cfg_changes):
    cfg, flags, rcfg = load_all(flight_enabled=flight, carry_in_flight=carry)
    cfg = with_changes(cfg, **cfg_changes) if cfg_changes else cfg
    robot = MockRobot(rcfg, x=x, y=y, battery_pct=battery)
    mm = ModeManager(robot, world or MockWorld(), cfg, flags, rcfg)
    if settle:
        mm.run(1.5)
    return mm, robot


def fly_up(mm, alt=0.6):
    assert mm.takeoff(alt), mm.events[-1]
    assert mm.run(20, until=lambda m: m.mode == Mode.FLYING)


# ------------------------------------------------------------------ defaults
def test_flags_file_is_default_off():
    """Every flag off, except the documented rule-2 exceptions (tests/test_repo.py DEFAULT_ON: held-out passed + the
    user agreed): claw_palm_stop since 2026-11-29, vi_desaturate since 2026-11-30 (sim_dt stays off)."""
    _, flags, _ = load_all()
    from test_brain_flight import BRAIN_DEFAULT_ON          # + the v9 safety tier since 2026-12-03 (user agreed)
    assert {k for k, v in flags.items() if v} == {"claw_palm_stop", "vi_desaturate", *BRAIN_DEFAULT_ON}


def test_flight_disabled_by_default():
    mm, _ = make(flight=False)
    r = mm.takeoff()
    assert not r and r.code == Code.FLIGHT_DISABLED


# ------------------------------------------------------------------ takeoff only from a stable stance
def test_takeoff_from_stable_stance_reaches_altitude():
    mm, robot = make()
    fly_up(mm, 0.6)
    assert abs(robot.s.z - 0.6) < 0.06 and robot.s.armed and robot.s.leg_pose == "land"


def test_takeoff_refused_before_stance_settles():
    mm, _ = make(settle=False)
    mm.run(0.3)
    r = mm.takeoff()
    assert not r and r.code == Code.NOT_STABLE and "settled" in r.reason


@pytest.mark.parametrize("fault, text", [("tilt", "tilted"), ("feet", "feet"), ("drift", "still")])
def test_takeoff_refused_when_stance_unstable(fault, text):
    mm, robot = make()
    if fault == "tilt":
        robot.s.roll = 0.15           # 8.6 deg
    elif fault == "feet":
        robot.s.feet_contact = 3
    else:
        robot.s.vx = 0.03             # slow drift: below the "moving fast" threshold, above "still"
    r = mm.takeoff()
    assert not r and r.code == Code.NOT_STABLE and text in r.reason
    assert not robot.s.armed


def test_takeoff_refused_from_walking_mode():
    mm, robot = make()
    mm.walk(0.02, 0.0)                # slow walk: not "fast", but walking is not a stance
    mm.run(0.2)
    r = mm.takeoff()
    assert not r and r.code == Code.WRONG_MODE


def test_takeoff_refused_near_person_and_above_altitude_cap():
    w = MockWorld(people=[(1.0, 0.0)])
    mm, _ = make(world=w)
    r = mm.takeoff()
    assert not r and r.code == Code.PERSON_NEAR
    mm2, _ = make()
    r = mm2.takeoff(0.9)              # lab4 wall tops 1.0 m - 0.4 margin = 0.6 m cap
    assert not r and r.code == Code.ALTITUDE_LIMIT


# ------------------------------------------------------------------ mode switch refused while moving fast
def test_switch_refused_while_walking_fast():
    mm, robot = make()
    assert mm.walk(0.1, 0.0)
    mm.run(0.5)
    r = mm.takeoff()
    assert not r and r.code == Code.MOVING_TOO_FAST
    mm.stop()
    mm.run(1.5)
    assert mm.takeoff()


def test_land_refused_while_flying_fast_then_ok_after_slowing():
    mm, robot = make()
    fly_up(mm)
    assert mm.fly_to(1.5, 0.0, 0.6)
    mm.run(1.0)
    assert robot.s.ground_speed > 0.25
    r = mm.land()
    assert not r and r.code == Code.MOVING_TOO_FAST and mm.mode == Mode.FLYING
    mm.stop()
    mm.run(2.0)
    assert mm.land()
    assert mm.run(30, until=lambda m: m.mode == Mode.STANDING)


# ------------------------------------------------------------------ landing only on clear ground
def test_landing_on_clear_ground_disarms_and_stands():
    mm, robot = make()
    fly_up(mm)
    assert mm.land()
    assert mm.run(30, until=lambda m: m.mode == Mode.STANDING)
    assert robot.s.z == 0.0 and not robot.s.armed and robot.s.leg_pose == "stand"


@pytest.mark.parametrize("where, world", [
    ("on a box", MockWorld(obstacles=[Obstacle(1.0, 0.0, 0.2, 0.3, "box")])),
    ("near a person", MockWorld(people=[(1.6, 1.0)])),      # 1.9 m from takeoff, 1.2 m from the spot
    ("on a slope", MockWorld(slopes=[(1.0, 0.0, 0.3, 15.0)])),
    ("next to a wall", MockWorld()),
    ("in an avoided room", MockWorld(avoid={"room B"})),
])
def test_landing_refused_on_unclear_ground(where, world):
    mm, robot = make(world=world)
    fly_up(mm)
    target = {"next to a wall": (1.85, 0.0), "in an avoided room": (2.5, 0.0)}.get(where, (1.0, 0.0))
    r = mm.land(*target)
    assert not r and r.code == Code.LANDING_NOT_CLEAR, (where, r)
    assert mm.mode == Mode.FLYING and robot.s.armed


def test_fly_to_refused_into_avoided_room():
    mm, _ = make(world=MockWorld(avoid={"room B"}))
    fly_up(mm)
    r = mm.fly_to(3.0, 0.0, 0.6)
    assert not r and r.code == Code.NO_FLY_ZONE


# ------------------------------------------------------------------ emergency land on low battery
def test_emergency_land_on_low_battery():
    mm, robot = make(battery=45.0)
    fly_up(mm)
    robot.s.battery_pct = 19.0
    mm.run(0.1)
    assert mm.mode == Mode.EMERGENCY_LAND
    r = mm.fly_to(1.0, 1.0, 0.6)
    assert not r and r.code == Code.EMERGENCY
    assert mm.run(20, until=lambda m: m.mode == Mode.STANDING)
    assert not robot.s.armed and robot.s.z == 0.0


def test_low_battery_normal_landing_then_no_takeoff():
    mm, robot = make(battery=45.0)
    fly_up(mm)
    robot.s.battery_pct = 29.0
    mm.run(0.1)
    assert mm.mode == Mode.LANDING
    assert mm.run(30, until=lambda m: m.mode == Mode.STANDING)
    mm.run(1.5)
    r = mm.takeoff()
    assert not r and r.code == Code.BATTERY_LOW


def test_emergency_land_moves_to_nearest_clear_spot():
    mm, robot = make(world=MockWorld(obstacles=[Obstacle(0.6, 0.0, 0.15, 0.25, "box")]))
    fly_up(mm)
    assert mm.fly_to(0.6, 0.0, 0.6)          # hover over the box (0.25 m tall; 0.6 m cruise)
    mm.run(5)
    robot.s.battery_pct = 15.0
    mm.run(0.1)
    assert mm.mode == Mode.EMERGENCY_LAND
    assert mm.run(30, until=lambda m: m.mode == Mode.STANDING)
    # touched down within 0.1 m of a spot that is >= 0.35 m clear: the 0.225 m footprint is not on the box
    assert ((robot.s.x - 0.6) ** 2 + robot.s.y ** 2) ** 0.5 >= 0.15 + 0.225


def test_estop_in_air_lands_never_cuts_motors():
    mm, robot = make()
    fly_up(mm)
    mm.estop()
    assert mm.mode == Mode.EMERGENCY_LAND and robot.s.armed
    assert mm.run(20, until=lambda m: m.mode == Mode.STANDING)


def test_estop_on_ground_blocks_until_reset():
    mm, robot = make()
    mm.walk(0.1, 0)
    mm.estop()
    assert mm.mode == Mode.STOPPED
    assert not mm.walk(0.1, 0) and not mm.takeoff()
    mm.reset()
    mm.run(1.5)
    assert mm.takeoff()


# ------------------------------------------------------------------ payload limit
def test_never_take_off_over_payload_limit():
    mm, robot = make(carry=True)
    robot.s.payload_kg, robot.s.grip_confirmed = 0.120, True
    r = mm.takeoff()
    assert not r and r.code == Code.PAYLOAD_OVER_LIMIT and not robot.s.armed


def test_payload_flight_needs_flag_and_confirmed_grip():
    mm, robot = make(carry=False)
    robot.s.payload_kg, robot.s.grip_confirmed = 0.060, True
    assert mm.takeoff().code == Code.CARRY_IN_FLIGHT_OFF
    mm2, r2 = make(carry=True)
    r2.s.payload_kg, r2.s.grip_confirmed = 0.060, False
    assert mm2.takeoff().code == Code.GRIP_UNCONFIRMED
    r2.s.grip_confirmed = True
    assert mm2.takeoff()


def test_payload_limit_is_the_robot_yaml_value():
    """The 100 g rule lives in robot.yaml (payload.limit_kg); exactly the limit is allowed."""
    mm, robot = make(carry=True)
    robot.s.payload_kg, robot.s.grip_confirmed = mm.rcfg["payload"]["limit_kg"], True
    assert mm.takeoff()


# ------------------------------------------------------------------ battery accounting sanity
def test_mock_flight_drains_battery_at_budget_rate():
    mm, robot = make()
    fly_up(mm)
    b0 = robot.s.battery_pct
    mm.run(30)
    per_min = (b0 - robot.s.battery_pct) * 2
    # the budget's empty hover time uses the usable 80 %: expected %/min = 80 / flight_min_empty
    from gurdy4_core.robot import budget
    expect = 100 * mm.rcfg["power"]["usable_fraction"] / budget(mm.rcfg).flight_min_empty
    assert abs(per_min - expect) / expect < 0.05, (per_min, expect)


# ------------------------------------------------------------------ hold_position (Locate, flag belly_camera)
def test_hold_position_brings_a_drifted_body_back_to_the_goal_reached():
    """Gazebo vision run 20261129_095337: with no hold after "fly to" the body drifted 161 mm while Locate waited."""
    mm, robot = make()
    fly_up(mm)
    assert mm.fly_to(1.5, 0.0, 0.6)
    assert mm.run(30, until=lambda m: m._goal is None)
    robot.s.x -= 0.15                                   # the drift seen in Gazebo
    mm.run(0.2)
    assert robot.cmd[0] == 0.0                          # no hold (wind_hold off): nothing pulls it back
    assert mm.hold_position()
    assert mm._pos_hold == (1.5, 0.0, 0.6)              # the goal reached, not where the body drifted to
    mm.run(8.0)
    assert abs(robot.s.x - 1.5) < 0.005 and abs(robot.s.z - 0.6) < 0.01


def test_hold_position_ends_on_fly_to_land_and_is_refused_on_the_ground():
    mm, robot = make()
    assert not mm.hold_position()                       # standing
    fly_up(mm)
    assert mm.hold_position()
    assert mm._pos_hold is not None
    assert mm.fly_to(0.5, 0.0, 0.6) and mm._pos_hold is None
    assert mm.hold_position() and mm._goal is None      # the pending goal becomes the hold point
    assert mm._pos_hold == (0.5, 0.0, 0.6)
    assert mm.land(robot.s.x, robot.s.y) and mm._pos_hold is None
