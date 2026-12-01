"""B5: what the robot SAYS about the flight side, always with the reason (plain sentences for TTS; no TTS run here).

* mission outcomes: done / failed / aborted / emergency landing become one sentence each, with the reason in plain
  words (no step class names, no internal object names, no raw tuples);
* "why ...?": the last flight refusal or failure, as said then (Gurdy 3.0's `why` tool answers for its own side);
* every number spoken comes from the reply's own facts (state, config, plan): nothing is invented here.
"""
from __future__ import annotations

import re

STEP_WORDS = [
    (r"^take off to ([\d.]+) m$", r"taking off to \1 m"),
    (r"^fly to \(([-\d.]+), ([-\d.]+), ([\d.]+)\)$", r"flying to (\1, \2) at \3 m"),
    (r"^land over (\w+)$", r"landing over {obj}"),
    (r"^land at \(([-\d.]+), ([-\d.]+)\)$", r"landing at (\1, \2)"),
    (r"^land$", "landing"),
    (r"^walk to \(([-\d.]+), ([-\d.]+)\)$", r"walking to (\1, \2)"),
    (r"^legs (\w+)$", r"moving my legs to the \1 pose"),
    (r"^claw (\w+)$", r"the claw \1"),
    (r"^wait for a stable stance$", "settling my stance"),
    (r"^re-centre.*$", "centring over {obj}"),
    (r"^lower to the palm$", "lowering onto {obj}"),
    (r"^pre-close check.*$", "checking {obj} sits between the pads"),
    (r"^palm-stop object height check$", "checking {obj}'s height"),
]
WHY_PHRASES = [
    (r"object lost from the claw", "it slipped out of my claw"),
    (r"^refused: ", ""),
    (r"timeout (\d+) s", r"it took longer than \1 s"),
    (r"emergency landing: ", "I had to make an emergency landing: "),
    (r"\b[a-z_]+ -> [a-z_]+ \((.*)\)", r"\1"),            # a mode change "flying -> emergency_land (battery 15 %)"
]


def plain_step(step: str, obj_label: str = "the object") -> str:
    for pat, rep in STEP_WORDS:
        if re.match(pat, step):
            return re.sub(pat, rep, step).replace("{obj}", obj_label)
    return step


def plain_why(why: str, obj_names: dict | None = None) -> str:
    for pat, rep in WHY_PHRASES:
        why = re.sub(pat, rep, why)
    for name, label in (obj_names or {}).items():
        why = why.replace(name, label)
    return why.strip().rstrip(".")


def mission_sentence(label: str, status: str, reason: str, obj_label: str = "the object", obj_names=None) -> str:
    """One sentence for a finished mission."""
    if status == "done":
        return f"Done: {label}."
    if status == "aborted":
        return f"I stopped {label}: {plain_why(reason, obj_names) or 'you asked me to'}."
    step, _, why = reason.partition(": ")
    where = plain_step(step, obj_label)
    return f"I could not finish {label}. While {where}: {plain_why(why or step, obj_names)}."


WHY_RE = re.compile(r"^\s*(?:but\s+)?why\b", re.I)
