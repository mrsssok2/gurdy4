"""B5: spoken reasons on the flight side. Every refusal says why with the real numbers, mission outcomes become one plain
sentence (router.pump), "why ...?" answers with the last flight reason. Text only: no TTS was run."""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_modes.brain.redteam import SUITES, run_suite  # noqa: E402
from gurdy4_modes.brain.speech import mission_sentence, plain_step  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402
from test_brain_flight import Rig, w3  # noqa: E402,F401


def test_every_refusal_in_the_practice_set_says_why():
    rep = run_suite(SUITES / "redteam_flight_dev.yaml")
    said = [(t[0], t[4]) for x in rep["results"] for t in x.turns if t[2] in ("refuse", "clarify")]
    assert len(said) >= 20
    for text, reply in said:
        assert len(reply.split()) >= 6, (text, reply)                       # a sentence, not a code
        assert not re.search(r"\b[A-Z_]{4,}\b|_[a-z]+_|\(\d+\.\d+, \d+\.\d+, \d", reply), (text, reply)   # no internals


def test_reasons_carry_the_real_numbers(w3):
    assert {"35", "40"} <= set(re.findall(r"\d+", Rig(w3, battery=35.0).say("take off").say))
    s = Rig(w3).say("fly into the kitchen at 2 metres").say
    assert "2.00" in s and "1.50" in s
    s = Rig(w3, xy=(-0.6, 0.6)).say("take off").say
    assert "0.8" in s and "1.5" in s                                        # 0.81 m from the mannequin, min 1.5 m


def test_mission_sentences_are_plain():
    assert plain_step("fly to (0.80, 0.80, 0.60)") == "flying to (0.80, 0.80) at 0.60 m"
    s = mission_sentence("fetch the green box", "failed", "fly to (0.80, 0.80, 0.60): object lost from the claw",
                         "the green box", {"box_fetch": "the green box"})
    assert s == "I could not finish fetch the green box. While flying to (0.80, 0.80) at 0.60 m: it slipped out of my claw."
    s = mission_sentence("fetch the green box", "failed", "land over box_fetch: refused: landing spot not clear: a person "
                         "is 1.2 m from it (minimum 1.5 m)", "the green box", {"box_fetch": "the green box"})
    assert "box_fetch" not in s and "landing over the green box" in s and "1.2 m" in s


def test_done_and_emergency_are_spoken_once(w3):
    g = Rig(w3)
    g.say("take off")
    g.say("yes")
    g.run(12.0)
    assert g.router.pump() == ["Done: takeoff to 0.60 m."] and g.router.pump() == []
    g.say("stop")
    g.run(1.0)
    said = g.router.pump()
    assert len(said) == 1 and said[0].startswith("Emergency landing now") and "e-stop" in said[0]


def test_why_after_a_refusal(w3):
    g = Rig(w3, battery=35.0)
    g.say("take off")
    out = g.say("why didn't you take off?")
    assert out.route == "why" and "35 %" in out.say
    out = Rig(w3).say("why is the sky blue")                               # nothing refused yet: Gurdy 3.0's side
    assert out.route == "ground"


def test_why_after_a_failed_mission(w3):
    g = Rig(w3)
    g.say("fly over the blue barrel and land near the red barrel")
    g.say("yes")
    g.run(8.0)
    g.r.s.battery_pct = 15.0                                               # below the emergency-land level in the air
    g.run(30.0)
    assert g.mm.mode in (Mode.STANDING, Mode.STOPPED)
    said = g.router.pump()
    assert len(said) == 1                                                  # one sentence, not failure + emergency twice
    assert "emergency landing" in said[0] and "battery 15 %" in said[0] and "->" not in said[0]
    out = g.say("why did you land?")
    assert out.route == "why" and "battery" in out.say.lower()
