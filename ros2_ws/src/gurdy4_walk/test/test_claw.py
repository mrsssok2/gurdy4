"""Belly claw logic on the mock plant (seconds): force limit, secured check, empty / missed / unseen / slipping, and
"never open with an object in the air". Plus the manager guards that use it."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))
sys.path.insert(0, str(ROOT))

from gurdy4_modes.config import load_all, with_changes  # noqa: E402
from gurdy4_modes.state import Code, RobotState  # noqa: E402
from gurdy4_walk.claw import Claw, MockClawPlant  # noqa: E402

CFG, FLAGS, RCFG = load_all(claw_controller=True)
GROUND = RobotState(feet_contact=4, armed=False, z=0.0)
AIR = RobotState(feet_contact=0, armed=True, z=0.6)


def rig(width=0.05, reach=True, cfg=CFG, flags=FLAGS, seen=True):
    p = MockClawPlant(max_opening=RCFG["claw"]["max_opening"], reach_ok=lambda: reach)
    if width is not None:
        p.place_object(width)
    if not seen:
        p.object_seen = lambda: False
    return Claw(p, cfg, RCFG, flags), p


def run(claw, plant, seconds, dt=0.01):
    for _ in range(int(seconds / dt)):
        claw.update(dt)
        plant.step(dt)


def test_flag_off_refuses_every_command():
    c, _ = rig(flags=load_all()[1])
    assert not c.close() and not c.open(GROUND)


def test_close_on_object_secures_within_force_limit():
    c, p = rig(0.05)
    assert c.close()
    run(c, p, 3.0)
    assert c.state == "holding" and c.secured
    lim = min(CFG["claw"]["force_limit_n"], RCFG["claw"]["grip_force_n"])
    assert c.max_force_cmd <= lim + 1e-12 and p.max_force_seen <= lim + 1e-9
    assert p.force() >= CFG["claw"]["min_hold_force_n"]
    assert 0.05 - 0.004 < c.hold_opening < 0.05                       # pads compressed by F / k = 2.5 mm


def test_force_limit_is_clamped_to_the_servo_rating():
    cfg = with_changes(CFG, **{"claw.force_limit_n": 12.0})
    c, p = rig(0.05, cfg=cfg)
    c.close()
    run(c, p, 3.0)
    assert c.force_limit == RCFG["claw"]["grip_force_n"] and p.max_force_seen <= RCFG["claw"]["grip_force_n"] + 1e-9


def test_close_on_nothing_is_empty_not_secured():
    c, p = rig(None)
    c.close()
    run(c, p, 4.0)
    assert c.state == "empty" and not c.secured


def test_out_of_reach_object_is_missed():
    c, p = rig(0.05, reach=False)
    c.close()
    run(c, p, 4.0)
    assert c.state == "empty" and not c.secured


def test_object_not_seen_by_the_camera_is_never_secured():
    c, p = rig(0.05, seen=False)
    c.close()
    run(c, p, 5.0)
    assert c.state == "fault" and not c.secured


def test_too_little_squeeze_is_not_secured():
    cfg = with_changes(CFG, **{"claw.force_limit_n": 1.5})              # below min_hold_force_n 2.0
    c, p = rig(0.05, cfg=cfg)
    c.close()
    run(c, p, 5.0)
    assert not c.secured and c.state == "fault"


def test_slip_while_holding_is_detected():
    c, p = rig(0.05)
    c.close()
    run(c, p, 3.0)
    assert c.secured
    p.remove_object()
    run(c, p, 0.5)
    assert c.state == "lost" and not c.secured


def test_never_open_with_an_object_in_the_air():
    c, p = rig(0.05)
    c.close()
    run(c, p, 3.0)
    assert not c.open(AIR) and not c.release(AIR) and c.state == "holding"
    assert not c.open(RobotState(feet_contact=4, armed=True, z=0.0))      # on the ground but motors armed
    assert c.release(GROUND)
    run(c, p, 2.0)
    assert c.state == "open" and not c.secured


def test_empty_claw_can_open_anywhere():
    c, p = rig(None)
    c.close()
    run(c, p, 4.0)
    assert c.open(AIR)


# ------------------------------------------------------------------ manager guards that use the claw state
def _mm(**state):
    from gurdy4_modes.manager import ModeManager
    from gurdy4_modes.mock import MockRobot, MockWorld
    cfg, flags, rcfg = load_all(flight_enabled=True, carry_in_flight=True, claw_controller=True)
    r = MockRobot(rcfg)
    mm = ModeManager(r, MockWorld(), cfg, flags, rcfg)
    mm.run(1.5)
    for k, v in state.items():
        setattr(r.s, k, v)
    return mm, r


@pytest.mark.parametrize("state, code", [
    (dict(holding=True, payload_kg=0.0, grip_confirmed=True), Code.PAYLOAD_OVER_LIMIT),     # unknown mass
    (dict(holding=True, payload_kg=0.08, grip_confirmed=False), Code.GRIP_UNCONFIRMED),     # not secured
    (dict(holding=True, payload_kg=0.15, grip_confirmed=True), Code.PAYLOAD_OVER_LIMIT),    # over 100 g
])
def test_takeoff_refused_unless_object_secured_and_within_limit(state, code):
    mm, _ = _mm(**state)
    assert mm.takeoff(0.6).code == code


def test_grip_lost_in_flight_lands_at_once():
    from gurdy4_modes.state import Mode
    mm, r = _mm(holding=True, payload_kg=0.08, grip_confirmed=True)
    assert mm.takeoff(0.6) and mm.run(20, until=lambda m: m.mode == Mode.FLYING)
    r.s.grip_confirmed = False
    mm.run(0.2)
    assert mm.mode == Mode.LANDING and "grip lost" in mm.events[-1][2]
    assert mm.run(20, until=lambda m: m.mode == Mode.STANDING)


# ------------------------------------------------------------------ takeoff clearance with a carried object
# Gazebo run 20261128_035237: secured box in the claw, takeoff refused "something is above or right next to the
# robot". The check reads the world model; the box's entry stayed at its spawn point (20.5 mm from the robot).
def _held_setup(held=(0.0, 0.0, 0.0355, 0.04), grip=True, extra=()):
    from gurdy4_modes.mock import Obstacle
    from gurdy4_modes.state import Mode  # noqa: F401
    mm, r = _mm(holding=True, payload_kg=0.08, grip_confirmed=grip)
    r.s.held = held
    mm.world.obstacles = [Obstacle(0.0205, 0.0, 0.0355, 0.04, "box"), *extra]
    return mm, r


def test_carried_box_does_not_block_takeoff():
    mm, _ = _held_setup()
    assert mm.takeoff(0.6), mm.events[-1]


def test_real_obstacle_at_the_same_distance_still_refuses():
    from gurdy4_modes.mock import Obstacle
    # the same spot, but taller than the held box (a post), or wider: not inside the held volume
    for o in (Obstacle(0.0205, 0.0, 0.0355, 0.50, "post"), Obstacle(0.0205, 0.0, 0.10, 0.04, "crate")):
        mm, _ = _held_setup()
        mm.world.obstacles = [o]
        assert mm.takeoff(0.6).code == Code.CEILING_LOW, o
    # the held box excluded, but a second object 10 cm away inside the 0.35 m clearance still blocks
    mm, _ = _held_setup(extra=(Obstacle(0.10, 0.0, 0.02, 0.04, "can"),))
    assert mm.takeoff(0.6).code == Code.CEILING_LOW


def test_dropped_or_unconfirmed_box_is_not_excluded():
    mm, r = _held_setup(held=None)                       # box dropped: no held volume any more
    r.s.holding, r.s.payload_kg = False, 0.0
    assert mm.takeoff(0.6).code == Code.CEILING_LOW
    mm, _ = _held_setup(grip=False)                      # holding but the grip not confirmed
    res = mm.takeoff(0.6)
    assert not res and res.code in (Code.GRIP_UNCONFIRMED, Code.CEILING_LOW)


def test_gazebo_backend_reports_the_held_volume_only_while_secured():
    import numpy as np
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight/test"))
    import test_ros_robot_logic as T
    s = T.FakeSession(rigid=False)
    obj = dict(name="box", mass_kg=0.08, width_m=0.05, height_m=0.04)
    r = T.RosRobot(s, T.CFG, T.FLAGS, T.RCFG, T.MockWorld(), (1.48, -0.0035), obj=obj)
    assert r.state().held is None
    r.claw.close()
    r.claw.state, r.claw.secured = "holding", True
    r.claw.hold_opening = 0.05
    s.joints.update(finger_left_joint=0.025, finger_right_joint=0.025)
    r.plant.command(0.0, 5.0)
    r._step_rest(0.05)                                    # grasp secured here: anchor = claw xy now
    x0, y0 = float(s.p[0]), float(s.p[1])
    s.p = s.p + np.array([0.0, 0.057, 0.0])               # the body then moves 5.7 cm during the leg re-placement
    h = r.state().held
    assert h is not None and abs(h[0] - x0) < 1e-9 and abs(h[1] - y0) < 1e-9
    assert abs(h[2] - 0.05 / 2 * 1.42) < 1e-9 and h[3] == 0.04
    r.claw.state, r.claw.secured = "lost", False
    r._step_rest(0.05)
    assert r.state().held is None
