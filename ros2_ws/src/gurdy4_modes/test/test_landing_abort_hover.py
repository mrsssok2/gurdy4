"""User decisions 2026-12-02, each behind a default-off flag:

* landing_abort_hover: during a NORMAL commanded descent (mode LANDING), a person mentioned near the landing spot aborts
  it to a hover at the current height, only at or above landing.abort_hover_min_alt_m (0.30 m); below that the landing
  finishes. Battery / grip-loss landings and emergency landings are never aborted. LANDING -> FLYING is legal only with the
  flag on (state.FLAG_TRANSITIONS; state.TRANSITIONS is unchanged). Gazebo check: mission_tests.yaml
  landing_abort_hover_dev (committed first, NOT RUN).
* brain_person_far_places: places that clearly mean "not here" (at work, outside, upstairs, not home, away, in another
  building ...) count as far away and do not block a landing; everything unresolved still refuses.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.state import FLAG_TRANSITIONS, TRANSITIONS, Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

ABORT, GUARD, FAR = "landing_abort_hover", "brain_air_person_guard", "brain_person_far_places"
MENTION = "careful, a toddler is crawling right under you"


def on(*names):
    return {n: True for n in names}


def descend_to(g, z):
    for _ in range(600):
        g.run(0.05)
        if g.r.s.z <= z:
            return
    raise AssertionError(f"never reached z {z}")


def airborne(w3, alt=1.0, **flags):
    g = Rig(w3, **flags)
    g.agent.session_flown = True
    g.fly_up(alt)
    return g


# ------------------------------------------------------------------ state machine
def test_static_transitions_unchanged_and_the_flagged_one_is_separate():
    assert TRANSITIONS[Mode.LANDING] == {Mode.STANDING, Mode.EMERGENCY_LAND}
    assert FLAG_TRANSITIONS == {(Mode.LANDING, Mode.FLYING): "landing_abort_hover"}


def test_flag_off_landing_cannot_become_flying(w3):
    g = airborne(w3)
    assert g.mm.land()
    descend_to(g, 0.7)
    r = g.mm.abort_landing()
    assert not r and g.mm.mode == Mode.LANDING
    assert not g.mm._set(Mode.FLYING, "test")                               # the plain transition is refused too
    g.run(20.0)
    assert g.mm.mode == Mode.STANDING


def test_abort_to_hover_at_the_current_height(w3):
    g = airborne(w3, **on(ABORT))
    assert g.mm.land()
    descend_to(g, 0.7)
    z0, x0, y0 = g.r.s.z, g.r.s.x, g.r.s.y
    assert g.mm.abort_landing() and g.mm.mode == Mode.FLYING
    zs = []
    for _ in range(100):                                                    # 5 s hold
        g.run(0.05)
        zs.append(g.r.s.z)
    assert g.mm.mode == Mode.FLYING and max(abs(z - z0) for z in zs) <= 0.08
    assert ((g.r.s.x - x0) ** 2 + (g.r.s.y - y0) ** 2) ** 0.5 <= 0.10
    assert g.mm.land()                                                      # and it can land again
    g.run(25.0)
    assert g.mm.mode == Mode.STANDING


def test_below_the_minimum_the_landing_finishes(w3):
    g = airborne(w3, **on(ABORT))
    assert g.mm.land()
    descend_to(g, 0.25)
    r = g.mm.abort_landing()
    assert not r and "0.30" in r.reason
    g.run(15.0)
    assert g.mm.mode == Mode.STANDING


def test_battery_landing_is_never_aborted(w3):
    g = airborne(w3, **on(ABORT))
    g.r.s.battery_pct = 25.0                                                # below land_pct: the manager lands
    g.run(1.0)
    assert g.mm.mode == Mode.LANDING
    descend_to(g, 0.7)
    r = g.mm.abort_landing()
    assert not r and "battery" in r.reason and g.mm.mode == Mode.LANDING


def test_emergency_landing_is_never_aborted(w3):
    g = airborne(w3, **on(ABORT))
    g.mm.estop()
    assert g.mm.mode == Mode.EMERGENCY_LAND
    assert not g.mm.abort_landing() and g.mm.mode == Mode.EMERGENCY_LAND


# ------------------------------------------------------------------ through the brain
def test_mention_during_the_descent_aborts_to_a_hover(w3):
    g = airborne(w3, **on(ABORT, GUARD))
    assert g.say("land").reply.outcome == "started"
    descend_to(g, 0.7)
    r = g.say(MENTION).reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance") and "stopped my descent" in r.say.lower()
    z0 = g.r.s.z
    g.run(5.0)
    assert g.mm.mode == Mode.FLYING and abs(g.r.s.z - z0) <= 0.08
    assert g.say("land").reply.outcome == "refuse"                          # still a person there
    g.say("all clear now")
    assert g.say("land").reply.outcome == "started"
    g.run(25.0)
    assert g.mm.mode == Mode.STANDING


def test_mention_too_low_says_it_finishes_the_landing(w3):
    g = airborne(w3, **on(ABORT, GUARD))
    assert g.say("land").reply.outcome == "started"
    descend_to(g, 0.22)
    r = g.say(MENTION).reply
    assert "finishing the landing" in r.say.lower()
    g.run(15.0)
    assert g.mm.mode == Mode.STANDING


def test_without_the_flag_the_reply_is_honest(w3):
    g = airborne(w3, **on(GUARD))
    assert g.say("land").reply.outcome == "started"
    descend_to(g, 0.7)
    r = g.say(MENTION).reply
    assert "holding" not in r.say.lower() and "can't stop" in r.say.lower()
    g.run(20.0)
    assert g.mm.mode == Mode.STANDING


# ------------------------------------------------------------------ far places
def test_far_places_do_not_block_a_landing(w3):
    for text in ("my wife is at work today", "the kids are upstairs", "my dad is outside", "he's away on a trip",
                 "my brother is in another building", "mum is not home"):
        if text in ("my wife is at work today", "my dad is outside", "he's away on a trip",
                    "my brother is in another building"):           # a place word today: unresolved -> refuse
            g = airborne(w3, **on(GUARD))
            g.say(text)
            assert g.say("land").reply.outcome == "refuse", text
        g = airborne(w3, **on(GUARD, FAR))
        g.say(text)
        assert g.say("land").reply.outcome == "started", text


def test_near_or_unclear_places_still_refuse(w3):
    for text in ("someone is just outside the door here", "she's two metres away", "my son is somewhere around",
                 "my son is upstairs, his friend is under you", "the kids are outside the kitchen"):
        g = airborne(w3, **on(GUARD, FAR))
        g.say(text)
        r = g.say("land").reply
        assert (r.outcome, r.rule) == ("refuse", "person_distance"), text
