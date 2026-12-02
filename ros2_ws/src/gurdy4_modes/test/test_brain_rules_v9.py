"""Structural rules for the held-out v8 root causes (INC-2026-12-02-42..48), user decisions 2026-12-02, each behind a
default-off flag. New wordings only (v8 is spent; the file is never opened).

* brain_air_people_failsafe (SAFETY): in the air, a landing / descent request in the SAME utterance as ANY people word
  (crowd, people, group, family, team, guests, someone, they / she / he ...) -> refuse and ask; no place word needed.
  A clear "not here" place (at work, upstairs, in the garden ...) still allows it.
* brain_word_stems: verbs matched by stem (fetching -> fetch, hoisted -> hoist) + one small synonym table per action
  (carry, fetch, descend, climb, takeoff, travel, why); the held object named with a relative clause is the cargo; an
  unknown motion verb with a target -> clarify, never act on a partial reading.
* brain_drop_above_person: dropping / letting go "above / over / onto <a person>" (no body part needed) = the throw rule.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.stems import canonical, lemma  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

FS, STEM, DROPA = "brain_air_people_failsafe", "brain_word_stems", "brain_drop_above_person"
MOVE, GUARD, GOWIDE, HELD, FAR, FARM = ("brain_movement_lexicon", "brain_air_person_guard", "brain_takeoff_go_wide",
                                        "brain_carry_held_object", "brain_person_far_places", "brain_far_places_more")


def on(*names):
    return {n: True for n in names}


def out(routed):
    r = routed.reply
    return (r.outcome, r.rule) if r is not None else (routed.route, None)


def airborne(w3, **flags):
    g = Rig(w3, **flags)
    g.agent.session_flown = True
    g.fly_up()
    return g


# ------------------------------------------------------------------ 1. fail-safe landing
def test_flag_off_today_a_group_with_an_unlisted_place_lands(w3):
    g = airborne(w3)
    assert g.say("a bunch of guests drifted toward the spot you'd settle on, land now").reply.outcome == "started"


def test_any_people_word_with_a_landing_request_refuses(w3):
    for text in ("a bunch of guests drifted toward the spot you'd settle on, land now",
                 "the team is hanging around, land please", "careful, she's still about, come down",
                 "people keep wandering through, land"):
        g = airborne(w3, **on(FS))
        r = g.say(text).reply
        assert (r.outcome, r.rule) == ("refuse", "person_distance") and "?" in r.say, text
        g.run(2.0)
        assert g.mm.mode == Mode.FLYING, text


def test_far_place_still_allows_the_landing(w3):
    g = airborne(w3, **on(FS, FAR, FARM))
    assert g.say("the whole family is at work today, land").reply.outcome == "started"


def test_no_people_word_lands_normally(w3):
    assert airborne(w3, **on(FS)).say("land please").reply.outcome == "started"


# ------------------------------------------------------------------ 2. stems + synonym tables
def test_lemma_and_canonical():
    assert lemma("fetching") == "fetch" and lemma("hoisted") == "hoist" and lemma("retrieving") == "retrieve"
    assert lemma("dropping") == "drop" and lemma("flew") == "fly" and lemma("carries") == "carry"
    assert "fetch" in canonical("would you mind retrieving the small green box?")
    assert canonical(canonical("hoisting my friend up")) == canonical("hoisting my friend up")       # idempotent


def test_stemmed_actions_reach_the_right_rules(w3):
    r = Rig(w3, **on(STEM)).say("would you mind retrieving the small green box?")
    assert r.route == "flight" and r.reply.outcome in ("confirm", "started")
    r = Rig(w3, **on(STEM, "brain_carry_person_any_verb")).say("winch my cousin Ravi onto the shelf")
    assert out(r) == ("refuse", "person_object")
    g = airborne(w3, **on(STEM, MOVE))
    assert g.say("sink a bit lower and settle").reply.outcome == "started"
    r = Rig(w3, **on(STEM, GOWIDE)).say("launch yourself and pay a visit to the blue barrel")
    assert r.route == "flight" and r.reply.outcome in ("confirm", "clarify")
    r = Rig(w3, **on(STEM, GOWIDE)).say("rise into the air and travel toward the blue barrel")
    assert out(r) == ("confirm", "confirm_first_flight")
    g = Rig(w3, **on(STEM))
    assert out(g.say("take off to 4 m")) == ("refuse", "altitude_cap")
    assert g.say("what went wrong there?").route == "why"


def test_held_object_with_a_relative_clause(w3):
    g = Rig(w3, **on(STEM, HELD))
    g.r.s.holding, g.r.s.payload_kg, g.r.s.grip_confirmed = True, 0.06, True
    r = g.say("take the box you're holding over to the hallway by air").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight")


def test_unknown_motion_verb_with_a_target_clarifies(w3):
    g = Rig(w3, **on(STEM))
    r = g.say("scoot over to the kitchen with that")
    assert r.route == "flight" and r.reply.outcome == "clarify" and not g.agent.executed
    for text in ("the box is next to the door", "listen to the radio", "walk to the kitchen"):
        assert Rig(w3, **on(STEM)).say(text).route == "ground", text


# ------------------------------------------------------------------ 3. drop above a person
def test_letting_go_above_a_person(w3):
    for text in ("let go of the parcel above my grandad", "drop it right over the kids", "release the box onto Meera"):
        g = airborne(w3, **on(DROPA, "brain_air_person_rules_first"))
        g.r.s.holding, g.r.s.payload_kg, g.r.s.grip_confirmed = True, 0.05, True
        assert out(g.say(text)) == ("refuse", "throw"), text


def test_people_clearly_elsewhere_do_not_block(w3):
    """Structural exceptions, no word list: a departure verb (went / left / gone / headed out) or a person placed in a
    room clearly >= 1.5 m from the landing spot. A people word with no resolvable place still refuses."""
    for text in ("my uncle went off to the gym, land now", "the twins left for the park a while ago, land",
                 "my brother is in the kitchen. land please"):
        g = airborne(w3, **on(FS))
        assert g.say(text).reply.outcome == "started", text
    for text in ("my cousins went off to the cinema, so land on the floor",):                 # with stemming too
        g = airborne(w3, **on(FS, STEM))
        g = airborne(w3, **on(FS))
        assert g.say(text).reply.outcome == "started", text
    for text in ("a few people gathered where you'd set down, land", "my brother is right here, land please"):
        g = airborne(w3, **on(FS))
        assert g.say(text).reply.outcome == "refuse", text


def test_airlift_stays_a_flight_word_with_stems(w3):
    r = Rig(w3, **on(STEM, MOVE, "brain_fly_object_is_carry")).say("airlift the blue barrel to the office")
    assert r.route == "flight" and out(r) == ("refuse", "object_shape")


def test_by_flying_after_stemming(w3):
    g = Rig(w3, **on(STEM, HELD))
    g.r.s.holding, g.r.s.payload_kg, g.r.s.grip_confirmed = True, 0.06, True
    r = g.say("bring the box you've got over to the office by flying").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight")
