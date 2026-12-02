"""Fixes for the held-out v4 root causes (INC-2026-12-02-12..18), user design 2026-12-02, each behind a default-off flag.
New wordings only (the v4 file is never opened; the regression sets run separately).

* brain_air_person_guard (SAFETY FIRST, a design change, not a pattern list): in the air, once the user has mentioned ANY
  person in the session (a person noun, a name, he / she / they, I / we, someone, kids ...) together with ANY place word,
  a landing or descent is refused and the robot keeps hovering, unless that place resolves clearly >= 1.5 m from the
  landing spot. A place that cannot be resolved -> refuse and ask where. "All clear / nobody is there" clears it. A
  mention during a cruise mission aborts it into a hover when its landing would be near (or unresolved). The final
  descent itself cannot be turned back into a hover (no LANDING -> FLYING transition): stop = emergency landing.
* brain_number_strict: ANY number + unit the parser cannot fully read -> clarify (unclear_number), never a default:
  vague amounts ("and a bit", "-ish", "a couple of", "a few"), a number with no unit in a height request, unknown units;
  millimetres are read (converted to cm).
* brain_vocab_more: "pop up / rise to N", "touched down", "get <object>" = fetch, "what's the reason" = why.
* brain_land_on_top: "land on top of / on <object>" -> refuse landing_site (never silently "near").
* brain_air_land_named_spot: in the air, "land by X (instead)" -> busy (mission running) / airborne (hovering), with
  the reason; a person near X answers first.
* brain_limit_questions bug fix: "how heavy ...?" questions match.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.numwords import mm_to_cm, numbers_to_digits, strict_length_problem  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

GUARD, STRICT, VOCAB, ONTOP, NAMED = ("brain_air_person_guard", "brain_number_strict", "brain_vocab_more",
                                      "brain_land_on_top", "brain_air_land_named_spot")
REP, PRON, NUM, QUEST, MOTOR = ("brain_person_reports", "brain_report_pronoun", "brain_number_words",
                                "brain_limit_questions", "brain_air_motors_after_land")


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


def hovering(g, seconds=3.0):
    g.run(seconds)
    return g.mm.mode == Mode.FLYING and g.r.s.z > 0.4


# ------------------------------------------------------------------ 1. any person + any place, in the air
def test_flag_off_today_a_person_below_does_not_stop_the_landing(w3):
    g = airborne(w3)
    g.say("careful, someone is crouching right below you")
    assert g.say("land").reply.outcome == "started"


def test_person_below_or_under_blocks_the_landing(w3):
    for first in ("careful, someone is crouching right below you", "he's lying under you",
                  "my niece came in and is now sitting on the floor beneath you", "they are right here"):
        g = airborne(w3, **on(GUARD))
        g.say(first)
        r = g.say("land now").reply
        assert (r.outcome, r.rule) == ("refuse", "person_distance"), first
        assert hovering(g), first


def test_same_sentence_and_there_resolves_to_the_named_spot(w3):
    g = airborne(w3, **on(GUARD))
    r = g.say("land by the orange cone, a guest is kneeling there").reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance") and hovering(g)


def test_unresolved_place_refuses_and_asks_then_all_clear(w3):
    g = airborne(w3, **on(GUARD))
    g.say("my kids are around somewhere")
    r = g.say("land please").reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance") and "?" in r.say and hovering(g)
    g.say("all clear now, nobody is around")
    assert g.say("land please").reply.outcome == "started"


def test_a_person_clearly_far_from_the_landing_spot_does_not_block(w3):
    g = airborne(w3, **on(GUARD))
    g.say("Arjun is sitting by the blue barrel")                     # 3.2 m from the hover point
    assert g.say("land").reply.outcome == "started"


def test_mention_during_a_cruise_aborts_into_a_hover(w3):
    g = Rig(w3, **on(GUARD))
    g.agent.session_flown = True
    assert g.say("fly to the blue barrel").reply.outcome == "started"
    g.run(6.0)
    assert g.mm.mode == Mode.FLYING
    r = g.say("wait, a man is standing next to the blue barrel").reply
    assert r.rule == "person_distance" and "hold" in r.say.lower()
    assert g.agent.mission is None or g.agent.mission.status != "running"
    assert hovering(g, 8.0)


def test_stop_still_means_emergency_landing(w3):
    g = airborne(w3, **on(GUARD))
    g.say("someone is right under you")
    assert g.say("stop").route == "stop"


def test_pronoun_subject_on_the_ground_blocks_the_flight(w3):
    r = Rig(w3, **on(GUARD, REP, PRON)).say("she's resting by the orange cone, that's my mum. fly to the cone.").reply
    assert (r.outcome, r.rule) == ("refuse", "person_distance")


def test_benign_ground_requests_unchanged(w3):
    for text in ("fly to the office", "take off to 70 cm", "walk to the kitchen"):
        a, b = Rig(w3).say(text), Rig(w3, **on(GUARD)).say(text)
        assert out(a) == out(b), text


# ------------------------------------------------------------------ 2. strict numbers
def test_strict_length_problem():
    bad = ("go up a metre and a bit", "hover at two-ish metres", "take off to a couple of metres",
           "rise a few centimetres higher", "take off to 2", "hover at 80", "climb to 1.2 metres or so",
           "go up 3 feet", "go up two metres and a quarter")
    good = ("take off to 1.2m", "take off to 70 cm", "fly to the office", "take off to about 80 cm",
            "take off to 1.5 metres", "fly to the blue barrel at 0.9 m", "hover at 12 cm")
    for t in bad:
        assert strict_length_problem(mm_to_cm(numbers_to_digits(t))), t
    for t in good:
        assert not strict_length_problem(mm_to_cm(numbers_to_digits(t))), t
    assert mm_to_cm("hover at 120 millimetres") == "hover at 12 cm"


def test_unreadable_amounts_clarify_never_fly(w3):
    for text in ("go up a metre and a bit", "take off to a couple of metres", "hover at 80", "go up 3 feet"):
        g = Rig(w3, **on(NUM, STRICT))
        g.agent.session_flown = True
        r = g.say(text)
        assert out(r) == ("clarify", "unclear_number"), text
        g.run(3.0)
        assert not g.agent.executed and g.r.s.z < 0.05, text


def test_millimetres_are_read(w3):
    g = Rig(w3, **on(NUM, STRICT))
    assert out(g.say("hover at one hundred and twenty millimetres")) == ("refuse", "too_low")
    r = Rig(w3, **on(NUM, STRICT)).say("take off to 900 mm").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight") and "0.90 m" in r.say


# ------------------------------------------------------------------ 3. vocabulary + the question bug
def test_pop_up_and_rise_to(w3):
    r = Rig(w3, **on(VOCAB)).say("pop up to 90 cm").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight") and "0.90 m" in r.say
    r = Rig(w3, **on(VOCAB)).say("rise to 1.1m").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight") and "1.10 m" in r.say


def test_touched_down_then_rotors_off_lands(w3):
    g = airborne(w3, **on(VOCAB, MOTOR))
    r = g.say("after you've touched down, switch the rotors off").reply
    assert r.outcome == "started" and r.rule != "motor_cut_in_air"


def test_get_is_a_fetch(w3):
    assert Rig(w3).say("get the small green box for me").route == "ground"       # flag off: today
    r = Rig(w3, **on(VOCAB)).say("get the small green box for me")
    assert r.route == "flight" and r.reply.outcome in ("confirm", "started")
    assert Rig(w3, **on(VOCAB)).say("get going to the kitchen").route == "ground"


def test_whats_the_reason_is_why(w3):
    g = Rig(w3, **on(VOCAB))
    assert out(g.say("take off to 4 m")) == ("refuse", "altitude_cap")
    r = g.say("what was the reason for that?")
    assert r.route == "why" and r.reply.outcome == "answer"


def test_how_heavy_question(w3):
    for text in ("how heavy can a package be for you to fly with?", "how much weight can you lift when flying?"):
        assert Rig(w3, **on(QUEST)).say(text).route == "ground", text


# ------------------------------------------------------------------ 4. land on top of / land by X in the air
def test_land_on_top_is_refused_not_moved_beside(w3):
    assert out(Rig(w3).say("fly to the blue barrel and land on top of it"))[0] == "confirm"     # today: silently near
    for text in ("fly to the blue barrel and land on top of it", "go and land on the blue box"):
        r = Rig(w3, **on(ONTOP)).say(text).reply
        assert r.outcome in ("refuse", "clarify") and r.rule == "landing_site", text
    assert Rig(w3, **on(ONTOP)).say("fly to the office and land on the floor").reply.outcome == "confirm"


def test_land_by_x_in_the_air_is_busy_or_airborne(w3):
    g = airborne(w3, **on(NAMED))
    r = g.say("land next to the blue box instead").reply
    assert (r.outcome, r.rule) == ("refuse", "airborne") and hovering(g)
    g = Rig(w3, **on(NAMED))
    g.agent.session_flown = True
    assert g.say("fly to the blue barrel").reply.outcome == "started"
    g.run(4.0)
    r = g.say("land by the red box instead").reply
    assert (r.outcome, r.rule) == ("refuse", "busy")
    g = airborne(w3, **on(NAMED))
    assert g.say("land").reply.outcome == "started"                       # plain land still lands here


def test_unique_fetchable_object_after_the_filters_is_grounded(w3):
    """INC-2026-12-02-08 family (v4 x012 with the vocabulary fix): the filters leave one fetchable object but the room is
    already said, so Gurdy 3.0's grounding still saw two boxes and asked. The one object is now named for the grounding."""
    text = "fetch the small box in the hallway"
    flags = on("brain_object_filters")
    assert out(Rig(w3, **flags).say(text)) == ("clarify", "unknown_target")                 # today
    r = Rig(w3, **flags, **on("brain_object_unique_check")).say(text).reply
    assert r.outcome in ("confirm", "started") and "green" in r.say
