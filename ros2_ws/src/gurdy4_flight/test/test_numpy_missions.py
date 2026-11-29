"""Mode switching + claw mission on the numpy rigid-body model (real ModeManager, Claw, missions; NumpyRobot
backend). Offline: flight physics and payload mass are modelled, walking / leg kinematics / contact grasp are not."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight.numpy_robot import GraspObject, NumpyRobot  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import LegInfo  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.missions import CLAW_MISSION_FLAGS, Ctx, RouteLeg, RouteMission, claw_mission  # noqa: E402
from gurdy4_modes.mock import MockWorld, Obstacle  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402

BOX = dict(name="box", x=1.5, y=0.0, width_m=0.05, height_m=0.04, mass_kg=0.08)


def setup(flags, obj=None, battery=100.0, ki_v=1.5):
    cfg, f, rcfg = load_all(**flags)
    world = MockWorld()
    o = None
    if obj:
        o = GraspObject(**obj)
        world.obstacles.append(Obstacle(o.x, o.y, o.width / 2 * 1.42, o.height, o.name))
    r = NumpyRobot(rcfg, cfg, f, world=world, obj=o, battery_pct=battery, ki_v=ki_v)
    mm = ModeManager(r, world, cfg, f, rcfg)
    mm.run(1.5)
    return mm, r, o


def run(mm, r, mission, seconds=150.0, dt=0.05):
    mission.start()
    for _ in range(int(seconds / dt)):
        r.step(dt)
        mm.tick(dt)
        mission.tick(dt)
        if mission.finished and mm.mode in (Mode.STANDING, Mode.STOPPED):   # a failure in the air still lands first
            break
    return mission


@pytest.fixture(scope="module")
def claw_run():
    mm, r, o = setup({k: True for k in CLAW_MISSION_FLAGS}, obj=BOX)
    m = run(mm, r, claw_mission(Ctx(mm, claw=r.claw), "box", (BOX["x"], BOX["y"]), (0.0, 0.0), obj_height_m=BOX["height_m"]))
    return mm, r, o, m


def test_claw_mission_completes(claw_run):
    mm, r, o, m = claw_run
    assert m.status == "done", (m.reason, m.log[-6:])
    assert not o.held and not o.dropped_in_air
    assert abs(o.x) < 0.1 and abs(o.y) < 0.1                        # delivered at home
    assert mm.mode == Mode.STANDING and not r.armed and r.leg_pose == "stand"


def test_claw_mission_safety_numbers(claw_run):
    mm, r, o, m = claw_run
    assert len(r.touchdowns) == 2 and all(abs(v) <= 0.3 for v in r.touchdowns), r.touchdowns
    assert r.max_tilt_air < 15.0
    assert r.max_grip_force <= 5.0 + 1e-9
    i_close = [t for t, e in m.log if e == "done: claw close"][0]
    i_take2 = [t for t, e in m.log if e == "start: take off to 0.60 m"][1]
    assert i_close < i_take2                                        # secured before the second takeoff
    assert not [e for e in mm.events if e[1] == "illegal"]


def test_claw_mission_refused_with_any_flag_off():
    for off in CLAW_MISSION_FLAGS:
        flags = {k: k != off for k in CLAW_MISSION_FLAGS}
        mm, r, o = setup(flags, obj=BOX)
        m = claw_mission(Ctx(mm, claw=r.claw), "box", (1.5, 0.0), (0.0, 0.0))
        assert not m.start() and off in m.reason and "arm" not in r.log


def test_heavy_object_is_grabbed_but_never_flown():
    mm, r, o = setup({k: True for k in CLAW_MISSION_FLAGS}, obj={**BOX, "mass_kg": 0.14})
    m = run(mm, r, claw_mission(Ctx(mm, claw=r.claw), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=BOX["height_m"]))
    assert m.status == "failed" and "100 g" in m.reason
    assert r.log.count("arm") == 1 and mm.mode == Mode.STANDING        # only the empty flight out


def test_tall_object_cannot_be_landed_over():
    """The land-over rule (palm stop off: with it on, the height check refuses first, test below)."""
    mm, r, o = setup({**{k: True for k in CLAW_MISSION_FLAGS}, "claw_palm_stop": False}, obj={**BOX, "height_m": 0.066})
    m = run(mm, r, claw_mission(Ctx(mm, claw=r.claw), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=0.066))
    assert m.status == "failed" and "too tall" in m.reason
    assert mm.mode == Mode.STANDING and not r.armed                  # the mission aborted -> emergency descent


def test_palm_stop_refuses_the_66_mm_object_before_the_takeoff():
    """Default flags (palm stop on): the 66 mm object is refused by the palm-stop height check before anything moves."""
    mm, r, o = setup({k: True for k in CLAW_MISSION_FLAGS}, obj={**BOX, "height_m": 0.066})
    assert mm.flags["claw_palm_stop"]
    m = run(mm, r, claw_mission(Ctx(mm, claw=r.claw), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=0.066))
    assert m.status == "failed" and "refusing the palm-stop grasp" in m.reason and "66 mm" in m.reason
    assert "arm" not in r.log and mm.mode == Mode.STANDING


def test_payload_hover_needs_the_velocity_integrator():
    """Finding: without the flight-node velocity integrator the plugin's loop cannot hold altitude with an unmodelled
    80 g object: the takeoff WITH the object never gets within 5 cm of 0.6 m -> takeoff timeout -> emergency
    landing. The empty flight out works (the model mass is right)."""
    mm, r, o = setup({k: True for k in CLAW_MISSION_FLAGS}, obj=BOX, ki_v=0.0)
    m = run(mm, r, claw_mission(Ctx(mm, claw=r.claw), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=BOX["height_m"]))
    assert m.status == "failed" and "takeoff timeout" in m.reason
    assert [t for t, e in m.log if e == "done: claw close"]                 # it failed only after the grasp
    assert mm.mode == Mode.STANDING and not o.dropped_in_air


def test_walk_fly_walk_on_the_numpy_model():
    mm, r, _ = setup(dict(flight_enabled=True, auto_mode_choice=True, mode_switch_mission=True))
    route = [RouteLeg((0.5, 0.0), LegInfo(walk_length_m=0.5, fly_length_m=0.5)),
             RouteLeg((0.5, 3.5), LegInfo(walk_length_m=None, fly_length_m=3.5)),
             RouteLeg((0.0, 3.5), LegInfo(walk_length_m=0.5, fly_length_m=0.5))]
    m = run(mm, r, RouteMission(Ctx(mm), route), seconds=200)
    assert m.status == "done", (m.reason, m.log[-6:])
    seq = [e[2].split(" (")[0] for e in mm.events if e[1] == "mode"]
    assert seq == ["standing -> walking", "walking -> standing", "standing -> takeoff", "takeoff -> flying",
                   "flying -> landing", "landing -> standing", "standing -> walking", "walking -> standing"], seq
    assert abs(r.m.p[0]) < 0.08 and abs(r.m.p[1] - 3.5) < 0.08
    assert len(r.touchdowns) == 1 and abs(r.touchdowns[0]) <= 0.3 and r.max_tilt_air < 15
