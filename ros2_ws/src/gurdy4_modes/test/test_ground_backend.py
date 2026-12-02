"""Ground commands -> the gurdy4 robot (docs/ground_commands_plan.md G1-G3, flag brain_ground_backend, off).

G1 Gurdy4Backend: Gurdy 3.0's RobotBackend on the gurdy4 ModeManager + World3D: walk-only routes (never a flight),
refused in the air, perception tools honestly "not available on this robot yet" (user decision 2026-12-01).
G2 the world: lab4_air's ground truth (rooms, objects) as map facts, labelled "map".
G3 wiring: the UNCHANGED Gurdy 3.0 agent on this backend; one shared busy / stop state with the flight agent (the
ground walk runs in the flight agent's mission slot). Mock robot here; NOT RUN in Gazebo (G5 needs the real crawl).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.ground_backend import NOT_AVAILABLE, Gurdy4Backend, make_ground_agent  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

FLAG = "brain_ground_backend"


def rig(w3, **flags):
    g = Rig(w3, **{FLAG: True, **flags})
    b = Gurdy4Backend(g.agent)
    return g, b


def walk_until_done(g, b, seconds=120.0):
    evs = []
    t = 0.0
    while t < seconds:
        g.run(0.5)
        t += 0.5
        evs += b.poll_events()
        if any(e["type"] == "task_finished" for e in evs):
            break
    return evs


def test_implements_every_gurdy3_backend_method(w3):
    from brain.tools.backend import missing_methods
    _, b = rig(w3)
    assert missing_methods(b) == []


def test_go_to_a_room_walks_there_and_never_flies(w3):
    g, b = rig(w3)
    r = b.go_to(place="office")
    assert r.ok and r.data["state"] == "started" and r.data["estimate"]["distance_m"] > 0
    assert g.agent.busy                                               # one shared busy state with the flight agent
    evs = walk_until_done(g, b)
    fin = [e for e in evs if e["type"] == "task_finished"]
    assert fin and fin[0]["result"] == "reached"
    assert g.agent.w3.room_of(g.r.s.x, g.r.s.y) == "room B"
    assert all("takeoff" not in e[2].lower() and "flying" not in e[2] for e in g.mm.events if e[1] == "mode")


def test_a_fly_only_goal_is_refused_with_the_reason(w3):
    g, b = rig(w3)
    r = b.go_to(object={"class": "box", "color": "red", "size": "small"})      # on the 0.75 m table
    assert not r.ok and r.code in ("NO_PATH", "REFUSED") and "fly" in r.error["message"].lower()
    g.run(2.0)
    assert g.mm.mode == Mode.STANDING and not g.agent.executed


def test_refused_while_flying(w3):
    g, b = rig(w3)
    g.fly_up()
    for r in (b.go_to(place="office"), b.walk(direction="forward", distance_m=1.0), b.return_home()):
        assert not r.ok and r.code == "REFUSED" and "land" in r.error["message"].lower()


def test_stop_ends_the_ground_walk_shared_state(w3):
    g, b = rig(w3)
    assert b.go_to(place="office").ok
    g.run(2.0)
    g.say("stop")                                                     # the router's stop: the flight agent's stop
    g.run(1.0)
    assert not g.agent.busy and g.mm.mode in (Mode.STANDING, Mode.STOPPED)
    evs = b.poll_events()
    assert any(e["type"] == "task_finished" and e["result"] == "cancelled" for e in evs)


def test_walk_relative_and_return_home(w3):
    g, b = rig(w3)
    assert b.walk(direction="forward", distance_m=0.8).ok
    walk_until_done(g, b, 60.0)
    assert g.r.s.x > 0.6
    assert b.return_home().ok
    walk_until_done(g, b, 60.0)
    assert abs(g.r.s.x) < 0.1 and abs(g.r.s.y) < 0.1


def test_perception_tools_are_honestly_not_available(w3):
    _, b = rig(w3)
    for r in (b.find(object={"class": "box"}), b.explore(), b.inspect(object={"class": "box"}), b.describe_view(),
              b.patrol(places=["office"])):
        assert not r.ok and r.code == "UNAVAILABLE" and NOT_AVAILABLE in r.error["message"]


def test_map_facts_are_labelled_map(w3):
    _, b = rig(w3)
    r = b.where_is(object={"class": "barrel", "color": "blue"})
    assert r.ok and r.data["objects"][0]["room"] == "room B" and r.data["source"] == "map"
    r = b.whats_nearby(radius_m=2.0)
    assert r.ok and r.data["source"] == "map"
    assert "office" in b.known_places() and "home" in b.known_places()
    s = b.status().data
    assert s["mode"] == "idle" and s["battery_pct"] == 100.0


def test_the_unchanged_gurdy3_agent_walks_the_gurdy4_robot(w3):
    g, b = rig(w3)
    agent = make_ground_agent(b)
    reply = agent.say("walk to the office").reply
    assert "office" in reply.lower()
    evs = walk_until_done(g, b)
    assert any(e["type"] == "task_finished" for e in evs)
    assert g.agent.w3.room_of(g.r.s.x, g.r.s.y) == "room B"
    assert g.mm.mode == Mode.STANDING and not any(e[1] == "mode" and "takeoff" in e[2] for e in g.mm.events)


def test_flag_off_keeps_gurdy3s_own_mock_world(w3):
    from gurdy4_modes.brain.ground_backend import ground_callable
    g = Rig(w3)
    say = ground_callable(g.agent, g.f)
    say("walk to the office")
    g.run(3.0)
    assert abs(g.r.s.x) < 1e-6 and abs(g.r.s.y) < 1e-6                 # flag off: nothing moves on gurdy4


def test_finish_events_carry_gurdy3s_fields_and_a_second_walk_works(w3):
    """The agent reads final_distance_m (KeyError before: a second command after a walk failed)."""
    g, b = rig(w3)
    agent = make_ground_agent(b)
    agent.say("walk to the office")
    g.run(150.0)
    reply = agent.say("return home").reply
    assert "wrong" not in reply.lower(), reply
    g.run(150.0)
    assert g.agent.w3.room_of(g.r.s.x, g.r.s.y) == "room A"
    fin = [e for e in b.events if e["type"] == "task_finished"]
    for k in ("reached", "target", "final_distance_m", "travelled_m", "duration_s", "stopped_reason", "task_id"):
        assert k in fin[0]["data"], k
