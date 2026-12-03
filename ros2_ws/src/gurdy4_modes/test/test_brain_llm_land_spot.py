"""INC-2026-12-03-04 (flag brain_llm_land_spot_kept, off): the LLM's call must keep the LANDING SPOT the user named.
The grounding rule 'nothing the user named may be dropped' covered object classes, people and rooms only, so a landing
spot that is a map feature (a pit, the stairs, a ledge, a trench ...) could be dropped: the model planned a plain landing
in the room and the agent asked for the first-takeoff yes instead of refusing. With the flag, a named landing spot that
the call does not land on rejects the call (the keyword path answers). Wordings are our own."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.llm_planner import FakeLLM, LLMPlanner, ground_problems  # noqa: E402
from gurdy4_modes.vln import load_vcfg  # noqa: E402

NAMES = load_vcfg()["room_names"]
ON = {"brain_llm_land_spot_kept": True}


def call(**a):
    return {"tool": "fly_to", "args": a}


def bad(text, c, flags=ON):
    return [p for p in ground_problems(c, text, NAMES, flags) if "landing spot" in p]


def test_a_dropped_map_feature_landing_spot_is_rejected():
    for text in ("fly to the kitchen and land inside the pit",
                 "head over to room b, then touch down on the stairs",
                 "go to the office and set down on the ledge please",
                 "fly to room a and land in the hole by the door"):
        assert bad(text, call(place="room A" if "room a" in text else "office", land=True)), text


def test_flag_off_is_unchanged():
    assert not bad("fly to the office and land inside the pit", call(place="office", land=True), flags={})


def test_kept_spots_still_pass():
    assert not bad("fly to the office and land in the office", call(place="office", land=True))
    assert not bad("fly to room b and land there", call(place="room B", land=True))
    assert not bad("fly over to the red box and land near it",
                   call(object={"class": "box", "color": "red"}, land=True))
    assert not bad("land next to the blue barrel", {"tool": "land", "args": {"near_object": {"class": "barrel", "color": "blue"}}})
    assert not bad("fly to the office and land", call(place="office", land=True))
    assert not bad("fly to the office and land in a minute", call(place="office", land=True))


def test_the_planner_falls_back_instead_of_using_the_call():
    text = "fly to the office and land inside the pit"
    p = LLMPlanner(FakeLLM({text: call(place="office", land=True)}), NAMES, flags=ON)
    cmd, why = p.plan(text)
    assert cmd is None and "landing spot" in why
