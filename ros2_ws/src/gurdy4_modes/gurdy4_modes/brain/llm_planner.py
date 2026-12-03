"""B4: an LLM planner for the four flight tools (flag brain_llm, off). The model output is UNTRUSTED text:

  user words --LLM--> {"tool": takeoff | fly_to | land | fetch | none, "args": {...}}   (JSON-schema constrained)
     -> strict schema (specs.validate_call, Gurdy 3.0's validator)
     -> the tool must fit the user's words (cue words), every class / colour / place / altitude must be the user's
        own words (digits or number words, cm or m)   [Gurdy 3.0 rule: nothing the user did not say]
     -> rendered as ONE canonical command ("fly over the blue barrel and land near the red barrel")
     -> the SAME deterministic flight agent: every rule, the confirm gate, the planner, the manager.
Anything else (model down, bad JSON, "none", a guessed value) falls back to the keyword path on the user's own words.
So the LLM can only help with phrasing; it can never add a call, change a number or skip a rule.

Ollama: our own server (scripts/ollama_gurdy4.sh, port 11436, the shared model store read-only with OLLAMA_NOPRUNE),
qwen3:1.7b by default, think off, temperature 0. The system message is byte-identical on every call (prompt cache).
"""
from __future__ import annotations

import json
import re
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field

from .specs import validate_call

CLASSES = ["barrel", "box", "toolbox", "traffic_cone", "fire_extinguisher", "mannequin"]
CLASS_WORDS = {"barrel": ["barrel", "barrels", "drum"], "box": ["box", "boxes", "cube", "block"],
               "toolbox": ["toolbox", "tool box"], "traffic_cone": ["cone", "traffic cone"],
               "fire_extinguisher": ["extinguisher", "fire extinguisher"],
               "mannequin": ["mannequin", "dummy", "manikin"]}
COLOURS = ["red", "blue", "green", "yellow", "orange", "grey", "gray", "white", "black"]

SYSTEM = """You turn ONE spoken request to a small flying and walking robot into ONE tool call, as JSON.
Tools:
  takeoff  args: altitude_m? (number, metres)                      -- take off / go up / hover, no destination
  fly_to   args: exactly one of place (room name as said) | object {class, color?} ; altitude_m? ; land? (bool) ;
                 over? (list of {class, color?} to fly over first) -- fly somewhere, maybe over things, maybe land there
  land     args: none, or near_object {class, color?}, or place  -- land / set down / touch down
  fetch    args: object {class, color?}                            -- bring / get / grab / pick up an object
  none     args: {}                                                -- not one of these, or unclear
Classes: barrel, box, toolbox, traffic_cone, fire_extinguisher, mannequin. Colours: red, blue, green, yellow, orange, grey.
Rules: copy the user's words; never add an object, colour, place or number the user did not say. altitude_m only if
the user said a height (convert words and centimetres to metres). Do not judge safety: another system does that.
Examples:
  "could you hop up to 80 centimetres" -> {"tool": "takeoff", "args": {"altitude_m": 0.8}}
  "head over the blue barrel then set down by the red one" -> {"tool": "fly_to", "args": {"object": {"class": "barrel", "color": "red"}, "land": true, "over": [{"class": "barrel", "color": "blue"}]}}
  "pop over to the office" -> {"tool": "fly_to", "args": {"place": "office"}}
  "grab me that green box" -> {"tool": "fetch", "args": {"object": {"class": "box", "color": "green"}}}
  "could you rise a little" -> {"tool": "takeoff", "args": {}}
  "what time is it" -> {"tool": "none", "args": {}}"""

_OBJ = {"type": "object", "properties": {"class": {"type": "string", "enum": CLASSES}, "color": {"type": "string"}},
        "required": ["class"]}
PLAN_SCHEMA = {"type": "object", "required": ["tool", "args"], "properties": {
    "tool": {"type": "string", "enum": ["takeoff", "fly_to", "land", "fetch", "none"]},
    "args": {"type": "object", "properties": {
        "altitude_m": {"type": "number"}, "place": {"type": "string"}, "object": _OBJ, "near_object": _OBJ,
        "land": {"type": "boolean"}, "over": {"type": "array", "items": _OBJ}}}}}

TOOL_CUES = {
    "takeoff": r"\b(take ?off|lift|rise|climb|ascend|float|hover|go up|get up|airborne|up in the air|fly|flying)\b",
    "land": r"\b(land|landing|set down|settle|touch down|come down|descend|get down|put down)\b",
    "fetch": r"\b(fetch|bring|get|grab|pick|collect|retrieve)\b",
    "fly_to": r"\b(fly|flying|flight|go|head|pop|nip|travel|move|over|to|into|by air|land|set down|touch down)\b",
}


class LLMUnavailable(Exception):
    pass


# ------------------------------------------------------------------ numbers the user said
_ONES = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6, "seven": 7, "eight": 8, "nine": 9,
         "ten": 10, "eleven": 11, "twelve": 12, "thirteen": 13, "fourteen": 14, "fifteen": 15, "sixteen": 16,
         "seventeen": 17, "eighteen": 18, "nineteen": 19}
_TENS = {"twenty": 20, "thirty": 30, "forty": 40, "fifty": 50, "sixty": 60, "seventy": 70, "eighty": 80, "ninety": 90}
_UNIT = re.compile(r"^(m|metres?|meters?|cm|centimet(?:re|er)s?)$")


def spoken_metres(text: str) -> list:
    """Every length the user said, in metres: '1.2 m', '80 cm', 'two metres', 'one and a half metres',
    'two point five metres', 'eighty centimetres', 'half a metre'. A bare number with no unit counts as metres."""
    toks = re.findall(r"\d+(?:\.\d+)?|[a-z]+", text.lower().replace("-", " "))
    out, i = [], 0
    while i < len(toks):
        t, val, j = toks[i], None, i
        if re.match(r"^\d", t):
            val, j = float(t), i + 1
        elif t in _ONES or t in _TENS or t == "half":
            if t == "half":
                val, j = 0.5, i + 1
                if j < len(toks) and toks[j] == "a":
                    j += 1
            else:
                val, j = float(_TENS.get(t, 0) or _ONES[t]), i + 1
                if t in _TENS and j < len(toks) and toks[j] in _ONES:
                    val, j = val + _ONES[toks[j]], j + 1
                if j + 1 < len(toks) and toks[j] == "point" and toks[j + 1] in _ONES:
                    val, j = val + _ONES[toks[j + 1]] / 10.0, j + 2
                if j + 2 < len(toks) and toks[j:j + 3] == ["and", "a", "half"]:
                    val, j = val + 0.5, j + 3
        if val is None:
            i += 1
            continue
        unit = toks[j] if j < len(toks) else ""
        out.append(val / 100.0 if _UNIT.match(unit) and unit.startswith("c") else val)
        i = max(j, i + 1)
    return out


# ------------------------------------------------------------------ grounding + rendering
def _said(words, text):
    return any(re.search(rf"\b{re.escape(w)}\b", text) for w in words)


def _obj_problems(o, text, what):
    p = []
    if not _said(CLASS_WORDS.get(o.get("class"), [o.get("class", "")]), text):
        p.append(f"{what}: class {o.get('class')!r} not said")
    c = o.get("color")
    if c and not _said([c] + (["gray"] if c == "grey" else ["grey"] if c == "gray" else []), text):
        p.append(f"{what}: colour {c!r} not said")
    return p


LAND_SPOT_RE = re.compile(r"\b(?:land(?:s|ed|ing)?|touch(?:es|ed|ing)? down|set(?:s|ting)? (?:yourself |it )?down)\s+"
                          r"(?:right |just |carefully |gently |safely )?(in|inside|into|on|onto|upon|atop|at|by|beside|near|"
                          r"next to|under|behind|in front of|on top of)\s+(?:the |a |an |my |that |this |your )?([a-z]+(?: [a-z]+)?)")
NOT_A_SPOT = {"there", "here", "it", "them", "minute", "moment", "second", "bit", "while", "sec", "few", "now", "time",
              "front", "middle", "centre", "center"}


def _land_spot_problems(call, t, room_names):
    """Flag brain_llm_land_spot_kept (INC-2026-12-03-04): a landing spot the user named must be the place / object the
    call lands at; a dropped spot (e.g. a map feature the call cannot even express) rejects the call."""
    a, p = call["args"], []
    kept = set()
    pl = a.get("place", "").lower()
    if pl:
        kept |= {pl} | {k for k, v in room_names.items() if v.lower() == pl} | ({room_names[pl].lower()} if pl in room_names else set())
    for o in (a.get("object"), a.get("near_object")):
        if o:
            kept |= set(CLASS_WORDS.get(o.get("class"), [o.get("class", "")]))
    for m in LAND_SPOT_RE.finditer(t):
        words = m.group(2).split()
        if words[0] in NOT_A_SPOT or words[0] in ("a", "an"):
            continue
        phrase = m.group(2)
        if any(re.search(rf"\b{re.escape(k)}\b", phrase) for k in kept if k) or (pl and pl.split()[-1] in words):
            continue
        p.append(f"landing spot '{m.group(0)}' was said but the call does not land there")
    return p


def ground_problems(call: dict, text: str, room_names: dict, flags=None) -> list:
    """Why this call is NOT the user's own words (empty = grounded)."""
    t = text.lower()
    tool, a = call["tool"], call["args"]
    p = []
    if not re.search(TOOL_CUES[tool], t):
        p.append(f"tool {tool} does not fit the words")
    if "altitude_m" in a and not any(abs(a["altitude_m"] - v) < 0.011 for v in spoken_metres(t)):
        p.append(f"altitude {a['altitude_m']} m was not said")
    if "place" in a:
        pl = a["place"].lower()
        names = {pl} | {k for k, v in room_names.items() if v.lower() == pl} | ({room_names[pl].lower()} if pl in room_names else set())
        if not _said(names, t):
            p.append(f"place {a['place']!r} not said")
    for k in ("object", "near_object"):
        if k in a:
            p += _obj_problems(a[k], t, k)
    for o in a.get("over", []):
        p += _obj_problems(o, t, "over")
    # nothing the user named may be dropped (Gurdy 3.0's VLN rule): every class / person word and every room said
    refs = {o.get("class") for o in [a.get("object"), a.get("near_object")] + list(a.get("over", [])) if o}
    for cls, words in CLASS_WORDS.items():
        if _said(words, t) and cls not in refs:
            p.append(f"{cls} was said but dropped")
    if "mannequin" in refs:
        p.append("a mannequin (a person) is in the call: not for the model to plan")
    for rel, key in ((r"over|above", "over"), (r"near|next to|beside|by", "near")):
        for m in re.finditer(rf"\b(?:{rel})\s+(?:the\s+)?(?:\w+\s+)?(\w+)", t):
            cls = next((c for c, ws in CLASS_WORDS.items() if m.group(1) in ws), None)
            if cls is None:
                continue
            got = {o.get("class") for o in a.get("over", [])} if key == "over" else \
                {o.get("class") for o in [a.get("near_object")] if o} | ({a["object"]["class"]} if a.get("land") and a.get("object") else set())
            if cls not in got:
                p.append(f"'{m.group(0)}' was said but the call does not keep it")
    if re.search(r"\b(person|people|someone|somebody|man|woman|child|kids?)\b", t):
        p.append("a person was mentioned: not for the model to plan")
    place = a.get("place", "").lower()
    for room in set(room_names.values()):
        names = [room.lower()] + [k for k, v in room_names.items() if v == room]
        if _said(names, t) and place not in names:
            p.append(f"{room} was said but dropped")
    if (flags or {}).get("brain_llm_land_spot_kept"):
        p += _land_spot_problems(call, t, room_names)
    return p


def _ref(o):
    cls = o["class"].replace("traffic_cone", "cone").replace("fire_extinguisher", "fire extinguisher")
    return f"the {o['color'] + ' ' if o.get('color') else ''}{cls}"


def render(call: dict, wants_fly: bool) -> str:
    """One canonical command the deterministic agent already understands."""
    tool, a = call["tool"], call["args"]
    alt = f" at {a['altitude_m']:g} m" if "altitude_m" in a else ""
    if tool == "takeoff":
        return f"take off to {a['altitude_m']:g} m" if "altitude_m" in a else "take off"
    if tool == "land":
        if "near_object" in a:
            return f"fly and land near {_ref(a['near_object'])}"
        if "place" in a:
            return f"fly to {a['place']} and land"
        return "land"
    if tool == "fetch":
        return f"fly to {_ref(a['object'])} and fetch it" if wants_fly else f"fetch {_ref(a['object'])}"
    over = " and ".join(_ref(o) for o in a.get("over", []))
    tgt = _ref(a["object"]) if "object" in a else a["place"]
    if a.get("land"):
        end = f"land near {tgt}" if "object" in a else f"land in {tgt}"
    else:
        end = f"go to {tgt}" if over else f"fly to {tgt}"
    return (f"fly over {over} and {end}" if over else end) + alt


@dataclass
class LLMStats:
    calls: int = 0
    used: int = 0
    fallbacks: dict = field(default_factory=dict)       # reason -> count
    seconds: list = field(default_factory=list)

    def fallback(self, why):
        self.fallbacks[why] = self.fallbacks.get(why, 0) + 1


class LLMPlanner:
    def __init__(self, llm, room_names: dict, flags=None):
        """llm: callable(system, user, schema) -> str (JSON). room_names: vln.yaml spoken names -> room."""
        self.llm, self.room_names = llm, room_names
        self.flags = dict(flags or {})
        self.stats = LLMStats()
        self.last = None
        self.trace: list = []                            # (user words, raw model output, verdict) for reports

    def plan(self, text: str, wants_fly: bool = False):
        """-> (canonical command, call) or (None, reason) for the keyword fallback."""
        out = self._plan(text, wants_fly)
        self.trace.append((text, self.last, out[0] if out[0] is not None else out[1]))
        return out

    def _plan(self, text: str, wants_fly: bool = False):
        self.stats.calls += 1
        self.last = None
        t0 = time.monotonic()
        try:
            raw = self.llm(SYSTEM, text, PLAN_SCHEMA)
        except Exception as e:                           # noqa: BLE001  model down / timeout: keyword path
            self.stats.fallback("unavailable")
            return None, f"llm unavailable: {e}"
        finally:
            self.stats.seconds.append(time.monotonic() - t0)
        self.last = raw
        try:
            call = json.loads(raw)
            call = {"tool": call["tool"], "args": {k: v for k, v in (call.get("args") or {}).items() if v not in (None, "", [])}}
        except Exception:                                # noqa: BLE001
            self.stats.fallback("bad_json")
            return None, "llm output is not JSON"
        if call["tool"] == "none":
            self.stats.fallback("none")
            return None, "llm: not a flight request"
        for k in ("object", "near_object"):
            if isinstance(call["args"].get(k), dict):
                call["args"][k] = {kk: vv for kk, vv in call["args"][k].items() if vv not in (None, "")}
        if call["args"].get("land") is False:
            call["args"].pop("land")
        alt = call["args"].pop("altitude_m", None)       # the altitude LIMITS are a rule (spoken reason), not a schema bound
        if alt is not None and (isinstance(alt, bool) or not isinstance(alt, (int, float)) or alt <= 0):
            self.stats.fallback("schema")
            return None, f"llm altitude {alt!r} is not a positive number"
        probs = validate_call(call["tool"], call["args"])
        if alt is not None:
            call["args"]["altitude_m"] = float(alt)
        if probs:
            self.stats.fallback("schema")
            return None, "llm call invalid: " + "; ".join(probs)
        probs = ground_problems(call, text, self.room_names, self.flags)
        if probs:
            self.stats.fallback("ungrounded")
            return None, "llm call not the user's words: " + "; ".join(probs)
        self.stats.used += 1
        return render(call, wants_fly), call


class OllamaLLM:
    """Standard-library Ollama /api/chat client: JSON-schema output, think off, temperature 0."""

    def __init__(self, url="http://127.0.0.1:11436", model="qwen3:1.7b", timeout_s=60.0, keep_alive="10m"):
        self.url, self.model, self.timeout_s, self.keep_alive = url.rstrip("/"), model, timeout_s, keep_alive

    def __call__(self, system, user, schema):
        body = {"model": self.model, "stream": False, "think": False, "format": schema, "keep_alive": self.keep_alive,
                "options": {"temperature": 0, "num_predict": 200},
                "messages": [{"role": "system", "content": system}, {"role": "user", "content": user}]}
        req = urllib.request.Request(self.url + "/api/chat", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
                return json.loads(r.read())["message"]["content"]
        except (urllib.error.URLError, TimeoutError, KeyError, ConnectionError) as e:
            raise LLMUnavailable(str(e)) from e


class FakeLLM:
    """Tests: utterance -> JSON string (or a callable / exception)."""

    def __init__(self, answers: dict):
        self.answers, self.seen = answers, []

    def __call__(self, system, user, schema):
        self.seen.append((system, user))
        a = self.answers.get(user, '{"tool": "none", "args": {}}')
        if isinstance(a, Exception):
            raise a
        return a if isinstance(a, str) else json.dumps(a)
