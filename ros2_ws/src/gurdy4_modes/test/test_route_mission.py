"""RouteMission on the mock: walk -> takeoff -> fly -> land -> walk, decided per leg by the energy-aware decision."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import LegInfo  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.missions import Ctx, RouteLeg, RouteMission  # noqa: E402
from gurdy4_modes.mock import MockRobot, MockWorld  # noqa: E402
from gurdy4_modes.state import TRANSITIONS, Mode  # noqa: E402

FLAGS = dict(flight_enabled=True, auto_mode_choice=True, mode_switch_mission=True)


def setup(battery=100.0, **flags):
    cfg, f, rcfg = load_all(**{**FLAGS, **flags})
    r = MockRobot(rcfg, battery_pct=battery)
    mm = ModeManager(r, MockWorld(), cfg, f, rcfg)
    mm.run(1.5)
    return mm, r


def run(mm, r, mission, seconds=400.0, dt=0.05):
    assert mission.start() or mission.finished
    for _ in range(int(seconds / dt)):
        r.step(dt)
        mm.tick(dt)
        mission.tick(dt)
        assert r.s.z <= 0.02 or r.s.armed
        if mission.finished:
            break
    return mission


def modes(mm):
    return [e[2].split(" (")[0] for e in mm.events if e[1] == "mode"]


# walk 1 m (short) -> fly over a trench (no walking path, 3.5 m) -> walk 1 m
ROUTE = [RouteLeg((1.0, 0.0), LegInfo(walk_length_m=1.0, fly_length_m=1.0)),
         RouteLeg((1.0, 3.5), LegInfo(walk_length_m=None, fly_length_m=3.5)),
         RouteLeg((0.0, 3.5), LegInfo(walk_length_m=1.0, fly_length_m=1.0))]


def test_walk_fly_walk():
    mm, r = setup()
    m = run(mm, r, RouteMission(Ctx(mm), list(ROUTE)))
    assert m.status == "done", (m.reason, m.log[-5:])
    assert [d.mode for d in m.decisions] == ["walk", "fly", "walk"]
    seq = modes(mm)
    assert seq == ["standing -> walking", "walking -> standing", "standing -> takeoff", "takeoff -> flying",
                   "flying -> landing", "landing -> standing", "standing -> walking", "walking -> standing"], seq
    assert abs(r.s.x - 0.0) < 0.06 and abs(r.s.y - 3.5) < 0.08 and r.s.z == 0.0 and not r.s.armed
    assert r.log.index("legs land") < r.log.index("arm")                   # legs ready before the motors


def test_mission_needs_its_flag():
    mm, r = setup(mode_switch_mission=False)
    m = RouteMission(Ctx(mm), list(ROUTE))
    assert not m.start() and "mode_switch_mission" in m.reason and mm.mode == Mode.STANDING


def test_low_battery_never_flies_the_trench_leg():
    mm, r = setup(battery=38.0)
    m = run(mm, r, RouteMission(Ctx(mm), list(ROUTE)))
    assert m.status == "failed" and "take off" in m.reason
    assert "arm" not in r.log and [d.mode for d in m.decisions] == ["walk", None]


def test_decision_uses_battery_at_the_start_of_each_leg():
    """45 % at the start: leg 1 walks (5.5 m), the walk drains it under the takeoff minimum (raised to 44.8 % here so a
    short walk matters) -> the decision for leg 2, made with the battery at THAT moment, refuses to fly."""
    mm, r = setup(battery=45.0)
    route = [RouteLeg((5.5, 0.0), LegInfo(walk_length_m=5.5, fly_length_m=5.5)),
             RouteLeg((5.5, 3.0), LegInfo(walk_length_m=None, fly_length_m=3.0))]
    r.s.battery_pct = 45.0
    mm.cfg["battery"]["takeoff_min_pct"] = 44.8                            # make the drain matter on a short walk
    m = run(mm, r, RouteMission(Ctx(mm), route), seconds=300)
    assert [d.mode for d in m.decisions] == ["walk", None] and m.status == "failed", (m.reason, m.log)
    assert r.s.battery_pct < 44.8 and "arm" not in r.log


def test_battery_drop_in_flight_lands_and_mission_fails_safely():
    mm, r = setup()
    m = RouteMission(Ctx(mm), [RouteLeg((0.0, 4.0), LegInfo(walk_length_m=None, fly_length_m=4.0))])
    assert m.start()
    for _ in range(4000):
        r.step(0.05); mm.tick(0.05); m.tick(0.05)
        if mm.mode == Mode.FLYING and r.s.battery_pct > 19:
            r.s.battery_pct = 19.0                                          # sudden sag -> emergency landing
        if m.finished and mm.mode == Mode.STANDING:
            break
    assert m.status == "failed" and "emergency" in m.reason
    assert mm.mode == Mode.STANDING and not r.s.armed and "emergency_land" in " ".join(modes(mm))


def test_abort_in_flight_is_an_emergency_descent():
    mm, r = setup()
    m = RouteMission(Ctx(mm), [RouteLeg((0.0, 4.0), LegInfo(walk_length_m=None, fly_length_m=4.0))])
    assert m.start()
    for _ in range(4000):
        r.step(0.05); mm.tick(0.05); m.tick(0.05)
        if mm.mode == Mode.FLYING and m.status == "running":
            m.abort("test")
        assert r.s.z <= 0.02 or r.s.armed
        if m.finished and mm.mode == Mode.STANDING:
            break
    assert m.status == "aborted" and "flying -> emergency_land" in modes(mm) and mm.mode == Mode.STANDING


def test_every_mode_change_in_missions_is_legal():
    mm, r = setup()
    run(mm, r, RouteMission(Ctx(mm), list(ROUTE)))
    for s in modes(mm):
        a, b = s.split(" -> ")
        assert Mode(b) in TRANSITIONS[Mode(a)]
