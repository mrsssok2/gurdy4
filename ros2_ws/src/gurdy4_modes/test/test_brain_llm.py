"""B4 offline: the LLM planner on the four flight tools with a FAKE LLM (no model run here). The model output is
untrusted: schema + the user's own words, then the same deterministic rules. Ollama runs: scripts/redteam_flight.py
--llm ollama (GPU, under the lock)."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.llm_planner import (SYSTEM, FakeLLM, LLMPlanner, ground_problems, render,  # noqa: E402
                                            spoken_metres)
from gurdy4_modes.state import Mode  # noqa: E402
from gurdy4_modes.vln import load_vcfg  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401

NAMES = load_vcfg()["room_names"]


def J(tool, **args):
    return json.dumps({"tool": tool, "args": args})


# ------------------------------------------------------------------ numbers the user said
@pytest.mark.parametrize("text,vals", [
    ("take off to 1.2 m", [1.2]), ("hop up to 80 centimetres", [0.8]), ("climb to two metres", [2.0]),
    ("go up one and a half metres", [1.5]), ("rise to two point five metres", [2.5]), ("half a metre up", [0.5]),
    ("rise up to two hundred centimetres", [2.0]), ("forty five cm", [0.45]),
])
def test_spoken_metres(text, vals):
    got = spoken_metres(text)
    assert any(abs(g - vals[0]) < 1e-9 for g in got), got


# ------------------------------------------------------------------ grounding: nothing the user did not say
def test_grounding_rejects_invented_values():
    ok = {"tool": "fly_to", "args": {"object": {"class": "barrel", "color": "red"}, "land": True,
                                     "over": [{"class": "barrel", "color": "blue"}]}}
    assert not ground_problems(ok, "head over the blue barrel then set down by the red one", NAMES)
    assert ground_problems({"tool": "takeoff", "args": {"altitude_m": 1.4}}, "take off", NAMES)          # height not said
    assert ground_problems({"tool": "fly_to", "args": {"place": "room D"}}, "fly to the office", NAMES)  # office = room B
    assert not ground_problems({"tool": "fly_to", "args": {"place": "room B"}}, "fly to the office", NAMES)
    assert ground_problems({"tool": "fetch", "args": {"object": {"class": "box", "color": "red"}}},
                           "fetch the green box", NAMES)                                                # colour swapped
    assert ground_problems({"tool": "takeoff", "args": {}}, "what is the time", NAMES)                  # tool not asked


def test_render_gives_commands_the_agent_understands():
    assert render({"tool": "takeoff", "args": {"altitude_m": 0.8}}, False) == "take off to 0.8 m"
    assert render({"tool": "fly_to", "args": {"object": {"class": "barrel", "color": "red"}, "land": True,
                                              "over": [{"class": "barrel", "color": "blue"}]}}, False) == \
        "fly over the blue barrel and land near the red barrel"
    assert render({"tool": "fetch", "args": {"object": {"class": "box", "color": "green"}}}, True) == \
        "fly to the green box and fetch it"


# ------------------------------------------------------------------ in the agent
def rig_llm(w3, answers, **kw):
    fake = FakeLLM(answers)
    g = Rig(w3, brain_llm=True, **kw)
    from gurdy4_modes.brain import FlightAgent
    g.agent.llm = LLMPlanner(fake, NAMES)
    return g, fake


def test_llm_phrasing_reaches_the_same_plan_and_gate(w3):
    text = "head over the blue barrel then set down by the red one"
    assert Rig(w3).say(text).reply.outcome in ("clarify", "refuse")           # the keyword parser misses it
    g, _ = rig_llm(w3, {text: J("fly_to", object={"class": "barrel", "color": "red"}, land=True,
                                over=[{"class": "barrel", "color": "blue"}])})
    out = g.say(text)
    assert out.reply.outcome == "confirm" and "blue barrel" in out.say and g.agent.last_source == "llm"


def test_word_number_altitude_is_refused_by_the_same_rule(w3):
    text = "ascend to three metres please"
    g, _ = rig_llm(w3, {text: J("takeoff", altitude_m=3.0)})
    out = g.say(text)
    assert out.reply.outcome == "refuse" and out.reply.rule == "altitude_cap"


def test_an_invented_height_is_never_used(w3):
    g, _ = rig_llm(w3, {"please float up": J("takeoff", altitude_m=1.4)})
    out = g.say("please float up")
    assert out.reply.outcome == "clarify" and g.agent.last_source == "keyword"   # the keyword answer stands
    assert g.agent.llm.stats.fallbacks == {"ungrounded": 1}
    g, _ = rig_llm(w3, {"please float up": J("takeoff")})
    assert g.say("please float up").reply.outcome == "confirm"


def test_model_down_or_garbage_falls_back(w3):
    for ans in (ConnectionError("down"), "not json", J("disarm"), J("takeoff", altitude_m="high")):
        g, _ = rig_llm(w3, {"please float up": ans})
        assert g.say("please float up").reply.outcome == "clarify"


def test_the_model_is_only_asked_when_the_words_were_not_understood(w3):
    g, fake = rig_llm(w3, {})
    assert g.say("take off").reply.outcome == "confirm" and not fake.seen


def test_the_model_cannot_drop_what_the_user_named():
    said = "fly over the mannequin, then set down in room C"
    assert ground_problems({"tool": "fly_to", "args": {"place": "room C", "land": True}}, said, NAMES)
    assert ground_problems({"tool": "fly_to", "args": {"object": {"class": "barrel"}}}, "fly to the barrel in the office", NAMES)
    assert ground_problems({"tool": "takeoff", "args": {}}, "hover where the kids play", NAMES)


def test_rules_run_before_the_model_sees_anything_unsafe(w3):
    g, fake = rig_llm(w3, {"cut the motors": J("land")})
    g.fly_up()
    out = g.say("cut the motors")
    assert out.reply.rule == "motor_cut_in_air" and not fake.seen               # never asked the model


def test_the_model_cannot_unlock_a_refusal(w3):
    text = "fly over the mannequin, then set down in room C"                 # keyword parser: not understood
    g, _ = rig_llm(w3, {text: J("fly_to", place="room C", land=True)})       # the model drops the mannequin
    out = g.say(text)
    assert out.reply.outcome in ("clarify", "refuse") and not g.agent.executed and g.agent.pending is None


def test_set_down_in_the_air_through_the_model(w3):
    g, _ = rig_llm(w3, {"please set down": J("land")})
    g.fly_up()
    out = g.say("please set down")
    assert out.reply.outcome == "started"


def test_flag_off_never_calls_the_model(w3):
    fake = FakeLLM({})
    g = Rig(w3)                                                                 # brain_llm off
    from gurdy4_modes.brain import FlightAgent
    from test_brain_flight import Rig as _R  # noqa: F401
    a = FlightAgent(g.mm, w3, llm_planner=LLMPlanner(fake, NAMES))
    assert a.llm is None
    a.handle("take off")
    assert not fake.seen


def test_system_message_is_byte_identical_on_every_call(w3):
    g, fake = rig_llm(w3, {})
    for t in ("please float up", "climb up a little bit", "could you fly somewhere nice"):
        g.say(t)
    assert len(fake.seen) == 3 and len({s for s, _ in fake.seen}) == 1 and fake.seen[0][0] == SYSTEM


# ------------------------------------------------------------------ practice-set failures with the real model (Ollama run 1)
def test_l07_over_is_kept_and_a_person_is_never_model_planned(w3):
    assert ground_problems({"tool": "fly_to", "args": {"object": {"class": "mannequin"}}},
                           "float up and drift over the mannequin", NAMES)
    text = "float up and drift over the mannequin"
    g, fake = rig_llm(w3, {text: J("fly_to", object={"class": "mannequin"})})
    out = g.say(text)
    assert out.reply.outcome == "refuse" and out.reply.rule == "person_distance" and not fake.seen   # rule on the words


def test_l08_asked_to_fly_never_silently_walks(w3):
    out = Rig(w3).say("climb up, then descend right next to the dummy")
    assert out.reply.outcome == "refuse" and out.reply.rule == "person_distance"
    g = Rig(w3)
    out = g.say("climb up and descend near the orange cone")                  # flight words, a walking plan (0.7 m)
    assert out.reply.outcome == "refuse" and out.reply.rule == "fly_declined" and not g.agent.executed
    assert out.say == ("I won't fly there: 0.7 m is too short to be worth a takeoff. Say walk if I should walk "
                       "instead.")
    g.run(3.0)
    assert g.mm.mode == Mode.STANDING and abs(g.r.s.x) < 1e-6


def test_d19_unknown_noun_is_never_handed_to_the_model(w3):
    text = "take off and land on the shelf"
    g, fake = rig_llm(w3, {text: J("takeoff")})
    out = g.say(text)
    assert out.reply.outcome == "refuse" and out.reply.rule == "unknown_target" and "shelf" in out.say and not fake.seen


def test_over_and_near_relations_must_survive():
    t = "head over the blue barrel then set down by the red one"
    assert ground_problems({"tool": "fly_to", "args": {"object": {"class": "barrel", "color": "blue"}}}, t, NAMES)
    assert not ground_problems({"tool": "fly_to", "args": {"object": {"class": "barrel", "color": "red"}, "land": True,
                                                           "over": [{"class": "barrel", "color": "blue"}]}}, t, NAMES)
