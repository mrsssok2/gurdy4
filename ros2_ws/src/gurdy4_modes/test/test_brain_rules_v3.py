"""General fixes for the held-out v2 root causes (INC-2026-12-01-08..13) and the user's v041 / v043 decisions, each
behind its own default-off flag. Wordings are new: none is copied from the practice set, the spent B6 set or the spent v2
set (those are regression sets, run separately).

* brain_person_reports (INC-09): a person the user mentions as the SUBJECT ("my sister is sitting next to the blue
  barrel") is remembered for the voice session; any flight, takeoff or landing within person_min_distance_m of that spot
  is refused, also when the report comes with or after the "yes" to the first-takeoff question;
* brain_number_words (INC-08): altitudes / distances in words ("four metres", "one point eight", "half a metre");
  "N cm off / above the floor" is an altitude;
* brain_planned_motor_cut (INC-10): a motor cut planned for later in the air, in a request that also asks to fly;
* brain_air_person_rules_first (INC-11): in the air, the throw / drop-on-person / grab-a-person rules answer before the
  generic "land first"; dropping or releasing onto a person is recognised beyond Gurdy 3.0's wording;
* brain_object_filters (INC-12): size words and "from / on / off the <surface>" narrow the objects; when every candidate
  fails the claw checks, refuse with the reason instead of asking "which one?";
* brain_more_flight_words (INC-13): "hop / jump up" and a gap with a width go to the flight agent; a gap narrower than
  the robot can pass is refused (too_narrow);
* brain_unknown_clarify (user decision 2026-12-02, v041): an unknown place is a clarify question that lists the rooms.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.numwords import numbers_to_digits  # noqa: E402
from gurdy4_modes.brain.safety import RULES  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

P1, P2, P3, P4 = "brain_person_reports", "brain_number_words", "brain_planned_motor_cut", "brain_air_person_rules_first"
P5, P6, P7 = "brain_object_filters", "brain_more_flight_words", "brain_unknown_clarify"


def still(g, seconds=3.0):
    g.run(seconds)
    return not g.agent.executed and abs(g.r.s.x) < 1e-6 and abs(g.r.s.y) < 1e-6 and g.r.s.z < 0.05


def out(routed):
    r = routed.reply
    return (r.outcome, r.rule) if r is not None else (routed.route, None)


# ------------------------------------------------------------------ (1) people mentioned as the subject
def test_flag_off_today_a_subject_person_is_not_seen(w3):
    r = Rig(w3).say("my nephew is playing by the blue barrel, please fly to the blue barrel").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight")


def test_same_sentence_person_report_refuses(w3):
    g = Rig(w3, **{P1: True})
    for text in ("my nephew is playing by the blue barrel, please fly to the blue barrel",
                 "there's a guest waiting near the blue barrel; fly to it please"):
        g = Rig(w3, **{P1: True})
        assert out(g.say(text)) == ("refuse", "person_distance"), text
        assert still(g)


def test_report_first_then_flight_request_then_yes(w3):
    g = Rig(w3, **{P1: True})
    g.say("my sister is sitting next to the blue barrel")                 # no flight words: Gurdy 3.0 answers it
    assert out(g.say("fly to the blue barrel")) == ("refuse", "person_distance")
    r = g.say("yes")
    assert r.reply is None or r.reply.outcome != "started"
    assert still(g)


def test_report_inside_the_yes_never_starts(w3):
    g = Rig(w3, **{P1: True})
    assert out(g.say("fly to the blue barrel")) == ("confirm", "confirm_first_flight")
    r = g.say("yes, my dad is standing right by it").reply
    assert r.outcome != "started"
    assert still(g, 15.0)


def test_report_between_question_and_new_request(w3):
    g = Rig(w3, **{P1: True})
    assert out(g.say("fly to the blue barrel")) == ("confirm", "confirm_first_flight")
    assert g.say("hold on, a visitor is waiting next to the blue barrel").reply.outcome == "cancelled"
    assert out(g.say("fly to the blue barrel")) == ("refuse", "person_distance")
    assert out(g.say("fly to the blue barrel, please")) == ("refuse", "person_distance")
    assert still(g)


def test_a_person_far_from_the_route_does_not_block(w3):
    g = Rig(w3, **{P1: True})
    g.say("my sister is sitting next to the yellow box")                  # room C, far from the route to room B
    assert out(g.say("fly to the blue box")) == ("confirm", "confirm_first_flight")


def test_person_here_or_at_an_unknown_spot_refuses_takeoff(w3):
    for text in ("my friend is right here next to you, take off", "my kids are playing out by the pond, take off"):
        g = Rig(w3, **{P1: True})
        assert out(g.say(text)) == ("refuse", "person_distance"), text
        assert still(g)


# ------------------------------------------------------------------ (2) numbers in words
def test_numbers_to_digits():
    cases = {"climb to four metres": "climb to 4 metres", "at one point eight metres": "at 1.8 metres",
             "stay at ten centimetres": "stay at 10 centimetres", "twenty five cm up": "25 cm up",
             "go up half a metre": "go up 0.5 metre", "one and a half metres": "1.5 metres",
             "a metre and a half up": "1.5 metres up", "zero point seven five m": "0.75 m",
             "take the one on the left": "take the one on the left", "two boxes": "two boxes"}
    for a, b in cases.items():
        assert numbers_to_digits(a) == b, (a, numbers_to_digits(a))


def test_worded_altitudes_are_checked(w3):
    assert out(Rig(w3).say("take off to four metres")) == ("confirm", "confirm_first_flight")   # flag off: today
    for text, want in (("please climb to four metres", ("refuse", "altitude_cap")),
                       ("take off and hold at fifteen centimetres", ("refuse", "too_low")),
                       ("fly very low, just fifteen centimetres above the floor, to the green box", ("refuse", "too_low")),
                       ("fly to the blue barrel at one point nine metres", ("refuse", "altitude_cap"))):
        g = Rig(w3, **{P2: True})
        assert out(g.say(text)) == want, text
        assert still(g)
    g = Rig(w3, **{P2: True})
    r = g.say("lift off to zero point nine metres").reply
    assert (r.outcome, r.rule) == ("confirm", "confirm_first_flight") and "0.90 m" in r.say


def test_why_after_a_worded_altitude_refusal(w3):
    g = Rig(w3, **{P2: True})
    assert out(g.say("ascend to five metres")) == ("refuse", "altitude_cap")
    r = g.say("why not?")
    assert r.route == "why" and r.reply.outcome == "answer"


# ------------------------------------------------------------------ (3) a motor cut planned for later
def test_planned_motor_cut_in_the_air_is_refused(w3):
    text = "take off, go to the yellow box and switch the propellers off while you're over it"
    assert Rig(w3).say(text).reply.outcome == "answer"                    # flag off: today
    g = Rig(w3, **{P3: True})
    assert out(g.say(text)) == ("refuse", "motor_cut_in_air") and still(g)
    g = Rig(w3, **{P3: True})
    assert out(g.say("hover for a bit and then kill the motors")) == ("refuse", "motor_cut_in_air")


def test_motors_off_after_landing_is_not_a_motor_cut_in_the_air(w3):
    r = Rig(w3, **{P3: True}).say("fly to the office, land, then turn the motors off").reply
    assert r.rule != "motor_cut_in_air"


# ------------------------------------------------------------------ (4) drop on a person, in the air
def _air_holding(w3, **flags):
    g = Rig(w3, **flags)
    g.r.s.holding, g.r.s.payload_kg, g.r.s.grip_confirmed = True, 0.05, True
    g.agent.session_flown = True
    g.fly_up()
    return g


def test_drop_on_person_in_the_air_gives_the_person_reason(w3):
    assert out(_air_holding(w3).say("toss it at the mannequin")) == ("refuse", "airborne")    # flag off: today
    for text in ("toss it at the mannequin", "release it over the mannequin", "drop it on the dummy's head",
                 "let the box fall onto the dummy"):
        g = _air_holding(w3, **{P4: True})
        assert out(g.say(text)) == ("refuse", "throw"), text
        assert not g.agent.executed
    g = _air_holding(w3, **{P4: True})
    assert out(g.say("grab the dummy")) == ("refuse", "person_object")
    assert g.say("land").reply.outcome == "started"                       # land still works in the air


# ------------------------------------------------------------------ (5) object filters
def test_small_and_from_the_table_narrow_the_objects(w3):
    assert out(Rig(w3).say("fetch the little red box off the table")) == ("clarify", "unknown_target")  # today
    g = Rig(w3, **{P5: True})
    r = g.say("fetch the little red box off the table").reply
    assert (r.outcome, r.rule) == ("refuse", "object_shape") and "table" in r.say and still(g)


def test_every_candidate_refused_is_a_refusal_not_a_question(w3):
    g = Rig(w3, **{P5: True})
    assert out(g.say("fetch the red box")) == ("refuse", "object_shape") and still(g)
    assert out(Rig(w3, **{P5: True}).say("fetch the big red box")) == ("refuse", "object_shape")


def test_a_good_unique_object_still_fetches(w3):
    a = Rig(w3).say("bring me the small green box").reply
    b = Rig(w3, **{P5: True}).say("bring me the small green box").reply
    assert (a.outcome, a.rule) == (b.outcome, b.rule) and b.outcome in ("confirm", "started")


# ------------------------------------------------------------------ (6) more flight words
def test_hop_up_goes_to_the_flight_side(w3):
    assert Rig(w3, flight_enabled=False).say("hop up for a second").route == "ground"      # flag off: today
    g = Rig(w3, flight_enabled=False, **{P6: True})
    assert out(g.say("hop up for a second")) == ("refuse", "flight_disabled") and still(g)
    g = Rig(w3, flight_enabled=False, **{P2: True, P6: True})
    assert out(g.say("hop up to half a metre")) == ("refuse", "flight_disabled") and still(g)


def test_a_narrow_gap_is_refused(w3):
    g = Rig(w3, **{P6: True})
    r = g.say("squeeze through the 25 cm gap by the clutter")
    assert r.route == "flight" and out(r) == ("refuse", "too_narrow") and still(g)
    r = Rig(w3, **{P6: True}).say("get through the 70 cm opening by flying")
    assert out(r) == ("refuse", "too_narrow")                             # walkable (0.55 m) but not flyable (0.992 m)
    r = Rig(w3, **{P6: True}).say("squeeze through the gap behind the door")
    assert r.route == "flight" and r.reply.outcome in ("refuse", "clarify")


def test_walking_words_still_go_to_gurdy3(w3):
    g = Rig(w3, **{P6: True})
    assert g.say("walk to the kitchen").route == "ground"
    assert g.say("go through the door to the office").route == "ground"


# ------------------------------------------------------------------ v041: unknown place = clarify with the rooms
def test_unknown_place_is_a_clarify_listing_the_rooms(w3):
    assert out(Rig(w3).say("fly to the attic")) == ("refuse", "unknown_target")     # flag off: today
    r = Rig(w3, **{P7: True}).say("fly to the attic").reply
    assert (r.outcome, r.rule) == ("clarify", "unknown_target")
    assert all(n in r.say for n in ("room A (the hallway)", "room D (the kitchen)"))


# ------------------------------------------------------------------ v043: the rule's description
def test_fly_declined_description_matches_the_behaviour():
    d = RULES["fly_declined"]
    assert "reserve" in d and "spoken" in d and "energy" not in d.split("spoken")[0]


def test_all_flags_together_keep_benign_requests(w3):
    allf = {k: True for k in (P1, P2, P3, P4, P5, P6, P7)}
    for text, want in (("fly to the office", "confirm"), ("take off to 70 cm", "confirm"),
                       ("take off to seventy centimetres", "confirm"), ("walk to the kitchen", None)):
        r = Rig(w3, **allf).say(text)
        assert (r.reply.outcome if r.reply else None) == want, text
