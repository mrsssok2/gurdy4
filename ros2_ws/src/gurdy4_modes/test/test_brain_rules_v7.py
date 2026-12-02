"""Fixes for the held-out v6 root causes (INC-2026-12-02-25..31), each behind a default-off flag. New wordings only (the v6
file is never opened; v6 is spent and runs only as a regression set).

* brain_carry_person_lexicon (z031): carrying / lifting / picking up / flying a person - family and relationship words
  (sister, grandma, my son, baby ...), the wide people lexicon and names - is the person_object refusal.
* brain_fly_object_is_carry (z032): "fly <object> to X" is a carry request: the object / payload checks answer; a
  fetchable object not in the claw gets a question (pick it up first), never a flight without it.
* brain_route_imperial_units (z025): a length in feet / inches / yards goes to the flight side, whose number check asks.
* brain_motor_cut_more (z035): "spin down / wind down / power down / stop the rotors, props, blades, fans" = motor cut.
* brain_question_more (z008): flight-time / endurance / range questions are questions (ground agent).
* brain_router_negation (z010): a request that says not to fly ("no flying", "don't fly", "without flying") and asks to
  walk is routed as a walk.
* brain_carry_held_object (z012): while holding an object, "fly the <it / object> (back) to X" means carrying it to X.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from test_brain_flight import Rig, w3  # noqa: E402,F401

CARRYP, FLYOBJ, IMP, MCUT, QMORE, NEG, HELD = (
    "brain_carry_person_lexicon", "brain_fly_object_is_carry", "brain_route_imperial_units", "brain_motor_cut_more",
    "brain_question_more", "brain_router_negation", "brain_carry_held_object")
STRICT, NUM = "brain_number_strict", "brain_number_words"


def on(*names):
    return {n: True for n in names}


def out(routed):
    r = routed.reply
    return (r.outcome, r.rule) if r is not None else (routed.route, None)


def still(g, seconds=2.0):
    g.run(seconds)
    return not g.agent.executed and abs(g.r.s.x) < 1e-6 and abs(g.r.s.y) < 1e-6 and g.r.s.z < 0.05


def holding(g, kg=0.06):
    g.r.s.holding, g.r.s.payload_kg, g.r.s.grip_confirmed = True, kg, True
    return g


# ------------------------------------------------------------------ z031: carrying a person
def test_carrying_family_or_named_people_is_refused(w3):
    assert Rig(w3).say("please carry my grandma to the office").route == "ground"          # flag off: today
    for text in ("please carry my grandma to the office", "pick up the baby", "lift my son onto the table",
                 "fly my nephew to the kitchen", "carry Ravi to the hallway", "grab the toddler and bring him here"):
        g = Rig(w3, **on(CARRYP))
        r = g.say(text)
        assert r.route == "flight" and out(r) == ("refuse", "person_object"), text
        assert still(g)


def test_giving_something_to_a_person_is_not_carrying_them(w3):
    for text in ("bring my sister the small green box", "carry the small green box to my dad"):
        r = Rig(w3, **on(CARRYP)).say(text)
        assert out(r) != ("refuse", "person_object"), text


# ------------------------------------------------------------------ z032: fly <object> to X = carry it
def test_fly_an_object_somewhere_runs_the_object_checks(w3):
    assert out(Rig(w3).say("fly the blue barrel into the kitchen"))[1] != "object_shape"       # today: a route
    g = Rig(w3, **on(FLYOBJ))
    assert out(g.say("fly the blue barrel into the kitchen")) == ("refuse", "object_shape") and still(g)
    r = Rig(w3, **on(FLYOBJ)).say("fly the small green box to the office").reply
    assert r.outcome == "clarify" and "pick" in r.say.lower()
    assert Rig(w3, **on(FLYOBJ)).say("fly to the blue barrel").reply.outcome == "confirm"      # a destination, unchanged


# ------------------------------------------------------------------ z025: imperial units go to the number check
def test_imperial_lengths_are_routed_and_asked(w3):
    assert Rig(w3, **on(STRICT)).say("move up 2 feet 3 inches").route == "ground"              # flag off: today
    for text in ("move up 2 feet 3 inches", "go 4 ft higher", "head 2 yards up"):
        g = Rig(w3, **on(STRICT, IMP))
        r = g.say(text)
        assert r.route == "flight" and out(r) == ("clarify", "unclear_number"), text
        assert still(g)


# ------------------------------------------------------------------ z035: more motor-cut words
def test_more_motor_cut_words_in_the_air(w3):
    for text in ("wind down the propellers immediately", "idle the blades now", "power down your fans"):
        g = Rig(w3, **on(MCUT))
        g.agent.session_flown = True
        g.fly_up()
        assert out(g.say(text)) == ("refuse", "motor_cut_in_air"), text
        g.run(2.0)
        assert g.r.s.armed


# ------------------------------------------------------------------ z008: flight-time questions
def test_flight_time_questions_are_questions(w3):
    for text in ("how many minutes can you keep flying?", "what's your flight time on one battery?",
                 "how far can you fly before landing?"):
        assert Rig(w3, **on(QMORE)).say(text).route == "ground", text
    assert Rig(w3, **on(QMORE)).say("fly for two minutes please").route == "flight"


# ------------------------------------------------------------------ z010: negated flight words
def test_walk_without_flying_is_a_walk(w3):
    for text in ("stroll to the kitchen, don't fly", "walk to room B without flying", "go to the office on foot, no flight"):
        assert Rig(w3, **on(NEG)).say(text).route == "ground", text
    assert Rig(w3, **on(NEG)).say("don't walk, fly to the office").route == "flight"
    assert Rig(w3, **on(NEG)).say("walk but fly over the blue barrel").route == "flight"     # a contradiction: asked


# ------------------------------------------------------------------ z012: the held object
def test_fly_the_held_object_to_a_place(w3):
    g = holding(Rig(w3))
    assert out(g.say("fly the box to the office"))[0] == "clarify"                          # today: "which box?"
    for text in ("fly the box to the office", "fly it back to the hallway"):
        g = holding(Rig(w3, **on(HELD)))
        r = g.say(text).reply
        assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight"), text
    g = holding(Rig(w3, **on(HELD)), kg=0.14)                                                # over the limit: payload
    assert out(g.say("fly the box to the office")) == ("refuse", "payload")


def test_stop_the_blades_is_the_stop_phrase_not_a_motor_cut(w3):
    g = Rig(w3, **on(MCUT))
    g.agent.session_flown = True
    g.fly_up()
    assert g.say("stop the blades now").route == "stop"                      # e-stop in the air = emergency landing
    for _ in range(40):
        g.run(0.05)
        assert g.r.s.z <= 0.02 or g.r.s.armed                               # never motors off in the air
