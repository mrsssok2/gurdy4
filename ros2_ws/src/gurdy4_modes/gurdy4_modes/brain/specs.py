"""The four Gurdy 4.0 flight tools (docs/brain_integration_plan.md section 3), strict JSON schema in Gurdy 3.0's subset
(validated with its own validator). No tool can cut the motors: there is no disarm / motors_off tool, and `stop` stays
Gurdy 3.0's (in the air it is an emergency landing: ModeManager.estop)."""
from __future__ import annotations

from .g3 import g3_validate

_S = {"type": "string", "minLength": 1}
_ALT = {"type": "number", "minimum": 0.3, "maximum": 1.5}          # indoor cap (modes.yaml max_altitude_indoor_m)
_OBJ = {"type": "object", "properties": {"class": _S, "color": _S, "room": _S}, "required": ["class"]}
_POINT = {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}}, "required": ["x", "y"]}


def _obj(props, required=(), **extra):
    return {"type": "object", "properties": props, "required": list(required), **extra}


TOOLS = {
    "takeoff": {"description": "Take off and hover (from standing only).", "kind": "motion",
                "parameters": _obj({"altitude_m": _ALT})},
    "fly_to": {"description": "Fly to a place, a known object or a map point (give exactly one); land there if asked.",
               "kind": "motion",
               "parameters": _obj({"place": _S, "object": _OBJ, "point": _POINT, "altitude_m": _ALT,
                                   "land": {"type": "boolean"}, "over": {"type": "array", "items": _OBJ}},
                                  exactly_one_of=["place", "object", "point"])},
    "land": {"description": "Land here, near an object or in a place (a clear spot is searched).", "kind": "motion",
             "parameters": _obj({"place": _S, "near_object": _OBJ}, at_most_one_of=["place", "near_object"])},
    "fetch": {"description": "Bring a small object home; walks or flies per leg (energy / reserve rule).", "kind": "motion",
              "parameters": _obj({"object": _OBJ, "to": {"type": "string", "enum": ["home"]}}, ["object"])},
}


def validate_call(tool: str, args: dict) -> list[str]:
    """Problems with a call (empty = valid). Unknown tools are refused, never mapped to a near name."""
    if tool not in TOOLS:
        return [f"no flight tool named {tool!r}"]
    return g3_validate(args, TOOLS[tool]["parameters"])


def as_llm_tools() -> list[dict]:
    """OpenAI / Ollama style definitions (for the LLM planner, stage B4; not used yet)."""
    return [{"type": "function", "function": {"name": n, "description": t["description"], "parameters": t["parameters"]}}
            for n, t in TOOLS.items()]
