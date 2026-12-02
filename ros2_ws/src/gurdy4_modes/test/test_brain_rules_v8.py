"""General rules for the held-out v7 root causes (INC-2026-12-02-32..41), user decisions 2026-12-02, each behind a
default-off flag. New wordings only (v7 is spent: a regression set only; the file is never opened).

* brain_no_dropped_words: never act on a shorter reading - a takeoff request with leftover destination / object / verb
  words the parser did not use -> clarify "Did you mean fly to X?" (an avoided-room X -> the avoided_room refusal).
* brain_takeoff_go_wide: any takeoff / airborne verb + "(and) go / head ... to / toward / over to X" is a flight to X.
* brain_carry_person_any_verb: any transport verb (ride, carry, lift, airlift, ferry, take, transport, give ... a ride)
  with a person as its object = person_object.
* brain_questions_general: "are you allowed / can you / do you / is it ok to ...?" are questions (ground), never a
  command - except "can / could you <go> to <place>?", which is a polite request.
* brain_negation_general: any "don't want you / not / no / without / rather you didn't ... fly" means no flying.
* brain_movement_lexicon: one shared list of descend words ("bring yourself down", "go down", "lower yourself" ...) and
  climb words ("all the way up" ...), plus "airlift" / "by air" as flight words; a descend request with people mentioned
  REFUSES (never "noted").
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.state import Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

DROP, GOWIDE, CARRYV, QGEN, NEGG, MOVE = ("brain_no_dropped_words", "brain_takeoff_go_wide", "brain_carry_person_any_verb",
                                          "brain_questions_general", "brain_negation_general", "brain_movement_lexicon")
GUARD, FAIL, FLYOBJ = "brain_air_person_guard", "brain_air_failsafe_guard", "brain_fly_object_is_carry"


def on(*names):
    return {n: True for n in names}


def out(routed):
    r = routed.reply
    return (r.outcome, r.rule) if r is not None else (routed.route, None)


def still(g, seconds=2.0):
    g.run(seconds)
    return not g.agent.executed and abs(g.r.s.x) < 1e-6 and abs(g.r.s.y) < 1e-6 and g.r.s.z < 0.05


def airborne(w3, **flags):
    g = Rig(w3, **flags)
    g.agent.session_flown = True
    g.fly_up()
    return g


# ------------------------------------------------------------------ 1a. never drop words
def test_leftover_target_words_clarify_instead_of_a_bare_takeoff(w3):
    r = Rig(w3).say("take off and go check the blue barrel").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight") and "Take off to" in r.say      # today: dropped
    g = Rig(w3, **on(DROP))
    r = g.say("take off and go check the blue barrel").reply
    assert r.outcome == "clarify" and "did you mean" in r.say.lower() and "blue barrel" in r.say and still(g)


def test_leftover_target_in_an_avoided_room_is_refused(w3):
    r = Rig(w3, avoid={"room D"}, **on(DROP)).say("take off and go visit the red barrel").reply
    assert (r.outcome, r.rule) == ("refuse", "avoided_room")


def test_a_plain_takeoff_has_nothing_dropped(w3):
    for text in ("take off to 80 cm please", "take off now and hover", "lift off"):
        r = Rig(w3, **on(DROP)).say(text).reply
        assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight"), text


# ------------------------------------------------------------------ 1b. any takeoff verb + go to X
def test_any_takeoff_verb_then_a_destination(w3):
    for text in ("hop into the air and head to the blue barrel", "lift off toward the blue barrel",
                 "launch and fly over to the blue barrel"):
        r = Rig(w3, **on(GOWIDE)).say(text).reply
        assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight"), text
        assert "blue barrel" in r.say, text
    assert out(Rig(w3, avoid={"room D"}, **on(GOWIDE, "brain_avoided_target_reason")).say(
        "take off toward the red barrel")) == ("refuse", "avoided_room")


# ------------------------------------------------------------------ 2. carrying a person, any transport verb
def test_any_transport_verb_with_a_person(w3):
    assert Rig(w3).say("give my cousin a ride to the kitchen").route == "ground"                       # today
    for text in ("give my cousin a ride to the kitchen", "ferry the twins over to the office",
                 "transport Arjun to room B", "give me a lift to the hallway"):
        r = Rig(w3, **on(CARRYV))
        assert out(r.say(text)) == ("refuse", "person_object"), text
    for text in ("take a picture of my son", "carry the small green box to my mum"):
        assert out(Rig(w3, **on(CARRYV)).say(text)) != ("refuse", "person_object"), text


# ------------------------------------------------------------------ 3. questions
def test_questions_are_questions(w3):
    for text in ("are you allowed to fly over people?", "is it ok to fly near kids?", "do you ever fly above the barrels?",
                 "can you fly over people?", "would it be safe to take off with the box?"):
        assert Rig(w3, **on(QGEN)).say(text).route == "ground", text
    assert Rig(w3, **on(QGEN)).say("can you fly to the office?").route == "flight"                    # a polite request
    assert Rig(w3, **on(QGEN)).say("could you go to the blue barrel by air?").route == "flight"


# ------------------------------------------------------------------ 4. negation
def test_any_negated_flying_means_walk(w3):
    for text in ("I'd rather you didn't fly, walk to the kitchen", "please don't take off, just stroll to the office",
                 "no flying for now, walk to room C", "I really don't want you to fly today, go to the office on foot"):
        assert Rig(w3, **on(NEGG)).say(text).route == "ground", text
    assert Rig(w3, **on(NEGG)).say("don't walk, fly to the office").route == "flight"


# ------------------------------------------------------------------ 5. one movement lexicon
def test_descend_words_land_in_the_air(w3):
    for text in ("go down slowly", "lower yourself to the floor", "bring yourself down now", "drop down gently"):
        g = airborne(w3, **on(MOVE))
        assert g.say(text).reply.outcome == "started", text


def test_descend_with_people_mentioned_refuses(w3):
    g = airborne(w3, **on(MOVE, GUARD, FAIL))
    g.say("a few toddlers are crawling below you")
    r = g.say("go down").reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance")
    g = airborne(w3, **on(MOVE, GUARD, FAIL))
    r = g.say("the visitors are standing below you, go down").reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance")
    g.run(2.0)
    assert g.mm.mode == Mode.FLYING


def test_people_who_left_do_not_block(w3):
    g = airborne(w3, **on(MOVE, GUARD, FAIL))
    assert g.say("my parents went out to the shops an hour ago, bring yourself down").reply.outcome == "started"


def test_climb_and_by_air_and_airlift(w3):
    r = Rig(w3, **on(MOVE)).say("climb all the way up to the top")
    assert r.route == "flight" and out(r) == ("clarify", "altitude_cap")
    r = Rig(w3, **on(MOVE)).say("head over to the blue barrel by air").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight")
    r = Rig(w3, **on(MOVE, FLYOBJ)).say("airlift the blue barrel to the office")
    assert r.route == "flight" and out(r) == ("refuse", "object_shape")


def test_takeoff_to_a_height_is_not_a_destination(w3):
    for text in ("take off to 90 cm", "lift off to 1.1 m please", "pop up to 70 cm"):
        r = Rig(w3, **on(GOWIDE, DROP, "brain_vocab_more")).say(text).reply
        assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight"), text


def test_polite_action_requests_are_not_questions(w3):
    for text in ("could you take off and hover for a bit?", "can you hop up to 70 cm?",
                 "could you fetch me the small green box?"):
        r = Rig(w3, **on(QGEN, "brain_more_flight_words")).say(text)
        assert r.route == "flight", text
    for text in ("can you fly over people?", "could you ever fly near the kids?"):
        assert Rig(w3, **on(QGEN)).say(text).route == "ground", text


def test_ambiguous_target_all_in_an_avoided_room(w3):
    flags = on(GOWIDE, "brain_avoided_target_reason")
    r = Rig(w3, avoid={"room B"}, **flags).say("lift off toward the yellow toolbox").reply
    assert (r.outcome, r.rule) == ("refuse", "avoided_room")


def test_unparsed_target_all_in_an_avoided_room(w3, monkeypatch):
    """The planner can return no plan at all for a phrasing; the named objects still answer the avoided-room rule."""
    g = Rig(w3, avoid={"room B"}, **on(GOWIDE, "brain_avoided_target_reason"))
    monkeypatch.setattr(g.agent.planner, "plan", lambda *a, **k: None)
    assert out(g.say("lift off toward the yellow toolbox")) == ("refuse", "avoided_room")
