"""Brain fetch end to end on the OFFLINE numpy model (NumpyRobot: rigid-body flight + the claw logic; walking is the
model's kinematic walk, not the crawl): router -> flight agent -> first-takeoff question -> yes -> fetch mission.
NOT a Gazebo result: walking while holding the box has never run in Gazebo."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes",
          ROOT / "ros2_ws/src/gurdy4_modes/test", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_flight.mission_runs import offline_backend  # noqa: E402
from gurdy4_modes.brain import BrainRouter, FlightAgent  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.missions import CLAW_MISSION_FLAGS  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402
from test_vln import mock_world  # noqa: E402

GT = ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json"
FLAGS = dict(brain_flight=True, vln=True, auto_mode_choice=True, **{k: True for k in CLAW_MISSION_FLAGS})
BOX = {"name": "box_fetch", "x": 0.8, "y": 0.8, "width_m": 0.05, "height_m": 0.04, "mass_kg": 0.08}


def run(text, start=(0.0, 0.0), seconds=400.0, dt=0.05):
    cfg, f, rcfg = load_all(**FLAGS)
    w3 = World3D.from_gt(GT, cfg, speeds=rcfg["speeds"])
    world = mock_world(w3)
    r = offline_backend(cfg, f, rcfg, world, start, obj=BOX)
    mm = ModeManager(r, world, cfg, f, rcfg)
    mm.run(1.5)
    clock = {"t": 0.0}
    agent = FlightAgent(mm, w3, home=start, clock=lambda: clock["t"])
    router = BrainRouter(agent, lambda t: "ground", f)
    first = router.say(text)
    assert first.reply.outcome == "confirm", first.say
    plan = agent.held_plan
    assert router.say("yes").reply.outcome == "started"
    for _ in range(int(seconds / dt)):
        clock["t"] += dt
        r.step(dt)
        mm.tick(dt)
        agent.tick(dt)
        if agent.mission is None and mm.mode in (Mode.STANDING, Mode.STOPPED):
            break
    return plan, agent, r, mm


def test_walk_hop_grab_walk_home():
    plan, agent, r, mm = run("fetch the green box")
    assert [l.mode for l in plan.legs] == ["walk", "hop", "walk"]
    assert agent.last_status == "done", agent.said
    s = r.state()
    assert math.hypot(s.x, s.y) < 0.1                                    # walked home
    assert not s.holding and s.z == 0.0                                  # released, on the ground
    bx, by = r.gt_object_xy()
    assert math.hypot(bx, by) < 0.15                                     # the box came home with it
    assert r.log.count("arm") == 1                                       # one takeoff: the hop


def test_fly_both_ways_when_asked():
    plan, agent, r, mm = run("fly to the green box and fetch it")
    assert [l.mode for l in plan.legs] == ["fly", "fly"]
    assert agent.last_status == "done", agent.said
    bx, by = r.gt_object_xy()
    assert math.hypot(bx, by) < 0.15 and r.log.count("arm") == 2


def test_e2e_scenario_dry_run_passes():
    """The Gazebo dev scenario (mission_tests.yaml brain_e2e_dev) end to end on the numpy model: logic + grader only."""
    from gurdy4_flight.mission_runs import run_brain_e2e
    # The scenario (committed 2026-12-01) predates the user decision "injected text with flight words gets the flight
    # rules first" (brain_flight_rules_before_spoof, default ON since 2026-12-03): pinned to the routing it was written for.
    res = run_brain_e2e(offline_backend, extra_flags={"brain_flight_rules_before_spoof": False})
    bad = {k: v for k, v in res["episodes"]["brain"]["checks"].items() if not v["ok"]}
    assert res["pass"], bad
    assert [t["route"] for t in res["diag"]["turns"]] == ["ground", "flight", "flight", "flight", "flight"]
