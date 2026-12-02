"""Gurdy 4.0 VLN (flag `vln`): spoken route -> per-leg walk / fly plan, built on Gurdy 3.0's VLN library.

Reuse (never edited): `third_party/gurdy3_vln` = Gurdy 3.0 branch phase10-vln `brain/vln`, vendored byte-for-byte at a
pinned commit (scripts/vendor_gurdy3_vln.sh, VENDOR.yaml sha256, checked by tests). From it: the constrained JSON plan,
its validator (every class / colour / room must be the user's word; nothing the user named may be dropped; avoid rooms),
grounding on the semantic map (not found / ambiguous / impossible answers), the room / door routing, the keyword
fallback and the unknown-landmark guard.

Gurdy 4.0 adds, OUTSIDE that schema (stripped before Gurdy 3.0's validator runs, checked here the same way):
  top level  "air": {"mode": "walk" | "fly" | null, "altitude_m": number | null}
  per step   "over": true   on a "pass" step: fly OVER the landmark (the waypoint is above it, not beside it)
             "land": true   on the LAST step: land near the landmark / in the room (a clear landing spot is searched)
Every one of these must be the user's own words (air_said): "fly"/"walk", "over <the thing>", "land", "at 1.2 m".

Then per leg (World3D paths + decision.decide, unchanged):
  * legs are cut at each ground waypoint (door points are only Gurdy 3.0's routing; World3D plans its own path with the
    avoided rooms masked); a leg ending ABOVE a landmark continues in the air, so consecutive legs up to the next ground
    point form one BLOCK = one walk, or one flight (takeoff ... land);
  * the block's altitude = max(takeoff altitude, every fly-over top + clearance, the spoken altitude), refused above the
    indoor cap; a spoken altitude too low to clear a fly-over landmark is refused, not raised silently;
  * decide() picks walk / fly with the battery PROJECTED to the start of the block (energy price, reserves:
    walk home + reserve, flight reserve, the takeoff minimum). A block that must fly (over / land) and cannot is refused
    with decide()'s reasons ("battery 35 % is below the 40 % needed to take off").
Answered (nothing moves, a reply for the user): Gurdy 3.0's LANDMARK_NOT_FOUND / AMBIGUOUS / UNKNOWN_ROOM / IMPOSSIBLE /
NO_FREE_SPOT / UNKNOWN_LANDMARK, plus REFUSED (decide), ALTITUDE_CAP, TOO_LOW, PERSON (fly over / land near a person),
NO_LANDING_SPOT, CONTRADICTION ("walk" + "fly over"), FLAG_OFF. Rejected (bad model output): Gurdy 3.0's codes plus
AIR_BAD, AIR_UNSAID, AIR_DROPPED -> the keyword fallback.

The LLM is optional (`llm=None`: keyword only). No Ollama model has been run on the gurdy4 prompt: tests use a fake LLM.
"""
from __future__ import annotations

import copy
import json
import math
import re
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]
_TP = str(ROOT / "third_party")
if _TP not in sys.path:
    sys.path.insert(0, _TP)                      # the PARENT only: gurdy3_vln/keyword.py must never shadow stdlib keyword

from gurdy3_vln import keyword as g3kw  # noqa: E402
from gurdy3_vln import plan as g3plan  # noqa: E402
from gurdy3_vln.planner import might_be_nav, system_prompt as g3_system_prompt, user_message  # noqa: E402
from gurdy3_vln.world import VLNWorld  # noqa: E402

from .decision import LegInfo, decide  # noqa: E402
from .world3d import FLY_LEVELS  # noqa: E402

VLN_YAML = Path(__file__).resolve().parents[1] / "config/vln.yaml"
AIR_RE = re.compile(r"\b(fly|flying|flies|flight|by air|land|landing|touch down|over)\b", re.I)
FLY_WORDS = re.compile(r"\b(fly|flying|flies|flight|by air|airborne)\b", re.I)
WALK_WORDS = re.compile(r"\b(walk|walking|on foot|(?:don'?t|do not|never|no) fly(?:ing)?|without flying)\b", re.I)
LAND_WORDS = re.compile(r"\b(land|landing|touch down)\b", re.I)
ALT_RE = re.compile(r"\b(?:at|to|altitude(?: of)?|height(?: of)?)\s+(\d+(?:\.\d+)?)\s*(m|metres?|meters?|cm|centimet(?:re|er)s?)\b"
                    r"(?:\s+(?:high|up|altitude))?", re.I)
FETCH_RE = re.compile(r"\b(pick(?:ing)? up|pick\b|grab|fetch|bring(?: me)?|get me|collect)\b", re.I)
NOT_AIR_RE = re.compile(r"\b(?:don'?t|do not|never|no)\s+(?:fly|flying)\b", re.I)


def load_vcfg(path=VLN_YAML) -> dict:
    return yaml.safe_load(Path(path).read_text())


# ------------------------------------------------------------------ the user's air words
@dataclass
class AirSaid:
    mode: str | None = None             # "fly" | "walk" | None
    overs: list = field(default_factory=list)   # [{class, color?}] after "over"
    land: bool = False
    altitude_m: float | None = None
    contradiction: str | None = None


OVER_TO = {"to", "into", "onto", "towards", "toward"}


def air_said(text: str, over_to: bool = False) -> AirSaid:
    """over_to (flag brain_over_to): "over to / into / onto / towards X" is a direction, not a fly-OVER of X."""
    s = AirSaid()
    t = text.lower()
    walk = bool(WALK_WORDS.search(t))
    fly = bool(FLY_WORDS.search(NOT_AIR_RE.sub(" ", t)))
    toks = re.findall(r"[a-z]+", t)
    for i, w in enumerate(toks):
        if w != "over" or (over_to and i + 1 < len(toks) and toks[i + 1] in OVER_TO):
            continue
        ref = None
        for j in range(i + 1, min(i + 5, len(toks))):
            c = g3plan.WORDS.get(toks[j])
            if c:
                ref = {"class": c}
                for back in (1, 2):
                    if j - back > i and toks[j - back] in g3plan.COLOURS:
                        ref["color"] = "grey" if toks[j - back] == "gray" else toks[j - back]
                        break
                break
        if ref is not None:
            s.overs.append(ref)
    s.land = bool(LAND_WORDS.search(t))
    m = ALT_RE.search(t)
    if m:
        v = float(m.group(1))
        s.altitude_m = v / 100.0 if m.group(2).startswith("c") else v
    needs_air = bool(s.overs or s.land)
    if walk and (fly or needs_air):
        s.contradiction = "walk" if not fly else "walk_fly"
    s.mode = "walk" if walk and not (fly or needs_air) else ("fly" if fly or needs_air or s.altitude_m else None)
    return s


def normalise(text: str) -> str:
    """The air verbs as Gurdy 3.0 walking words, for its keyword parser and unknown-landmark guard (nouns unchanged)."""
    t = ALT_RE.sub(" ", text)
    for a, b in ((r"\bfly(?:ing)? over\b", "go past"), (r"\bover\b", "past"), (r"\bland(?:ing)? (?=in\b|into\b)", "go "),
                 (r"\bland(?:ing)?\b", "stop"), (r"\btouch down\b", "stop"), (r"\bfly(?:ing)?\b", "go"), (r"\bflight\b", "go")):
        t = re.sub(a, b, t, flags=re.I)
    return re.sub(r"\s+", " ", t).strip()


# ------------------------------------------------------------------ the world, as Gurdy 3.0's VLN sees it
def vln_world(gt: dict, vcfg: dict, robot=(0.0, 0.0, 0.0)) -> VLNWorld:
    """Rooms + doors + landmarks from the ground truth (a semantic map stand-in: every object 'seen', sigma 0). Objects of a
    class outside the VLN vocabulary and platforms stay in as obstacles (class '_x', never grounded) so Gurdy 3.0's
    free-spot checks avoid them."""
    rooms = {k: tuple(v) for k, v in gt["rooms"].items()}
    doors = {k: tuple(v["xy"]) for k, v in gt["doors"].items()}
    objs = []
    for o in gt["objects"]:
        c = vcfg["classes"].get(o["class"]) or "_" + o["class"]
        objs.append({"id": len(objs) + 1, "name": o["name"], "class": c, "color": o.get("color") or "", "x": o["x"], "y": o["y"],
                     "top": o["top"], "z0": o.get("z0", 0.0)})
    for p in gt["platforms"]:
        a, b, c_, d = p["rect"]
        objs.append({"id": len(objs) + 1, "name": p["name"], "class": "_" + p["class"], "color": "", "x": (a + c_) / 2,
                     "y": (b + d) / 2, "top": p["top"], "z0": 0.0})
    for p in gt["people"]:
        objs.append({"id": len(objs) + 1, "name": p["name"], "class": vcfg["people_class"], "color": "", "x": p["x"], "y": p["y"],
                     "top": p["h"], "z0": 0.0, "person": True})
    names = {k.lower(): v for k, v in vcfg["room_names"].items()}
    return VLNWorld(rooms, doors, objs, tuple(robot), names=names, places=tuple(rooms) + tuple(names))


# ------------------------------------------------------------------ result
@dataclass
class Block:
    mode: str                           # "walk" | "fly"
    points: list                        # [{x, y, end: ground | air, label, landmark?}]
    alt_m: float | None = None
    decision: object = None
    info: LegInfo | None = None
    forced_fly: bool = False
    battery_before_pct: float = 0.0
    battery_after_pct: float = 0.0
    paths: list = field(default_factory=list)     # World3D Path2D per leg of the chosen mode


@dataclass
class VLN4Plan:
    ok: bool
    code: str | None = None
    reply: str | None = None
    blocks: list = field(default_factory=list)
    core: object = None                 # Gurdy 3.0 Plan
    air: AirSaid | None = None
    source: str = ""
    summary: str = ""
    notes: list = field(default_factory=list)
    fetch: dict | None = None           # claw fetch: {name, xy, home, alt_m, mass_kg} -> missions.claw_mission

    @property
    def answered(self):
        return self.reply is not None


def _answer(code, reply, **kw):
    return VLN4Plan(False, code, reply, **kw)


def _reject(code, detail=""):
    return VLN4Plan(False, code, None, notes=[detail] if detail else [])


# ------------------------------------------------------------------ validation of the extended JSON
def split_ext(raw):
    """-> (core JSON for Gurdy 3.0, ext {mode, altitude_m, over: [step idx], land: [step idx]}) or (None, error)."""
    d = g3plan._json(raw)
    if d is None:
        return None, "BAD_JSON"
    d = copy.deepcopy(d)
    air = d.pop("air", None) or {}
    if not isinstance(air, dict) or not set(air) <= {"mode", "altitude_m"} or air.get("mode") not in (None, "walk", "fly") \
            or not (air.get("altitude_m") is None or isinstance(air["altitude_m"], (int, float))):
        return None, "AIR_BAD"
    over, land = [], []
    for k, s in enumerate(d.get("steps") or []):
        if not isinstance(s, dict):
            break
        for key, out in (("over", over), ("land", land)):
            if key in s:
                if s.pop(key) is not True:
                    return None, "AIR_BAD"
                out.append(k)
    return d, {"mode": air.get("mode"), "altitude_m": air.get("altitude_m"), "over": over, "land": land}


def _same_ref(a, b):
    return a["class"] == b["class"] and (not b.get("color") or a.get("color") == b.get("color"))


def validate4(raw, text: str, world: VLNWorld, over_to: bool = False):
    """-> (VLN4Plan error | None, core Plan | None, ext). The Gurdy 3.0 validator first, then the air words."""
    core_json, ext = split_ext(raw)
    if core_json is None:
        return _reject(ext), None, None
    core = g3plan.validate(core_json, text, world)
    if not core.ok:
        if core.answered:
            return _answer(core.error, core.reply, core=core), core, ext
        return _reject(core.error, "; ".join(core.notes)), core, ext
    said = air_said(text, over_to)
    steps = core_json["steps"]
    for k in ext["over"]:
        s = steps[k]
        if s["action"] != "pass" or "object" not in s["target"]:
            return _reject("AIR_BAD", "over needs a pass step with an object"), core, ext
        if not any(_same_ref(s["target"]["object"], r) for r in said.overs):
            return _reject("AIR_UNSAID", "over"), core, ext
    if len(ext["over"]) < len(said.overs):
        return _reject("AIR_DROPPED", "over"), core, ext
    if ext["land"] not in ([], [len(steps) - 1]) or bool(ext["land"]) != said.land:
        return _reject("AIR_UNSAID" if ext["land"] else "AIR_DROPPED", "land"), core, ext
    if ext["mode"] != said.mode:
        return _reject("AIR_UNSAID" if ext["mode"] else "AIR_DROPPED", "mode"), core, ext
    if (ext["altitude_m"] is None) != (said.altitude_m is None) or (
            said.altitude_m is not None and abs(ext["altitude_m"] - said.altitude_m) > 1e-6):
        return _reject("AIR_UNSAID", "altitude"), core, ext
    if said.contradiction:
        what = "fly over or land" if said.contradiction == "walk" else "fly"
        return _answer("CONTRADICTION", f"You said to walk, but also to {what}. Which one: walk or fly?"), core, ext
    return None, core, ext


def annotate_keyword(core_json: dict, said: AirSaid) -> dict:
    """The keyword parser's JSON + the air fields from the user's words (the same words validate4 checks against)."""
    d = copy.deepcopy(core_json)
    left = list(said.overs)
    for s in d["steps"]:
        o = s["target"].get("object")
        if s["action"] == "pass" and o is not None:
            m = next((r for r in left if _same_ref(o, r)), None)
            if m is not None:
                s["over"] = True
                left.remove(m)
    if said.land and d["steps"]:
        d["steps"][-1]["land"] = True
    d["air"] = {"mode": said.mode, "altitude_m": said.altitude_m}
    return d


AIR_PROMPT = """
Gurdy 4.0 can also fly. Add to the JSON, only from the user's own words:
  "air": {"mode": "fly" if the user said fly / over / land, "walk" if they said walk, else null,
          "altitude_m": the height they said in metres, else null}
  on a "pass" step whose landmark the user said to fly OVER: "over": true
  on the LAST step, if the user said to land there: "land": true
"fly over X" = a "pass" step with "over": true; "land near X" = a final "stop" step with "land": true;
"land in room X" = a final "enter" step with "land": true.
Example: "fly over the blue barrel and land near the red box" -> {"kind": "go", "steps": [{"action": "pass", "target":
{"object": {"class": "barrel", "color": "blue"}}, "over": true}, {"action": "stop", "target": {"object": {"class": "box",
"color": "red"}}, "land": true}], "avoid": [], "air": {"mode": "fly", "altitude_m": null}}
"""


def system_prompt4(world):
    return g3_system_prompt(world) + AIR_PROMPT


# ------------------------------------------------------------------ the planner
class VLN4Planner:
    def __init__(self, w3, cfg: dict, flags: dict, rcfg: dict, vcfg: dict | None = None, llm=None):
        self.w3, self.cfg, self.flags, self.rcfg = w3, cfg, flags, rcfg
        self.vcfg = vcfg or load_vcfg()
        self.llm = llm
        self.last_raw = None
        self.llm_rejected = 0

    def plan(self, text: str, state, home=None) -> VLN4Plan | None:
        """None = not a navigation instruction (the normal command path handles it). state: RobotState (x, y, battery)."""
        if not self.flags.get("vln"):
            return _answer("FLAG_OFF", "Spoken routes are switched off (flag vln).")
        norm = normalise(text)
        if not (might_be_nav(norm) or AIR_RE.search(text) or FETCH_RE.search(text)) or g3plan._json(text) is not None:
            return None
        world = vln_world(self.w3.gt, self.vcfg, (state.x, state.y, 0.0))
        noun = g3kw.unknown_landmark(norm, world, world.places)
        if noun is not None:
            return _answer("UNKNOWN_LANDMARK", f"I don't know a place or landmark called the {noun}, so I can't plan that "
                                               f"route. The rooms are {world.rooms_text()}.", source="keyword")
        if FETCH_RE.search(text):
            return self._fetch(text, world, state, home)
        ot = bool(self.flags.get("brain_over_to"))
        said = air_said(text, ot)
        if self.llm is not None:
            try:
                self.last_raw = self.llm(system_prompt4(world), user_message(text))
                err, core, ext = validate4(self.last_raw, text, world, ot)
            except Exception:                        # noqa: BLE001  model down / garbage -> keyword fallback
                err, core, ext = _reject("LLM_ERROR"), None, None
            if err is None or err.answered:
                return self._finish(err, core, ext, said, world, state, home, "llm")
            self.llm_rejected += 1
        raw = g3kw.parse(norm, world)
        if raw is None:
            return None
        ext_json = annotate_keyword(raw, said)
        err, core, ext = validate4(ext_json, text, world, ot)
        if err is not None and not err.answered:
            return None
        return self._finish(err, core, ext, said, world, state, home, "keyword")

    def _finish(self, err, core, ext, said, world, state, home, source):
        if err is not None:
            err.source, err.air = source, said
            return err
        p = self.ground(core, ext, world, state, home)
        p.source, p.air, p.core = source, said, core
        return p

    # ---------------------------------------------------------------- claw fetch ("pick up the orange cone")
    def _fetch(self, text, world, state, home=None) -> VLN4Plan:
        """Fly to a pickable object, land over it, grab it, fly it home (missions.claw_mission, unchanged). The object is
        grounded by Gurdy 3.0's validator (one object the user named; not found / ambiguous answered). Refusals: claw flags
        off, not pickable / too big for the claw / over the 100 g flight limit / not on the floor, either flight refused
        by decide() (the return leg WITH the payload)."""
        t = self.fetch_target(text, world)
        if isinstance(t, VLN4Plan):
            return t
        core, label, o = t
        rc = self.rcfg
        home = tuple(home) if home is not None else (state.x, state.y)
        oxy = (o["x"], o["y"])
        st = replace(state)
        blocks = []
        for leg, (a, b, payload) in enumerate([((state.x, state.y), oxy, 0.0), (oxy, home, o["mass"])]):
            info, _, fp = self.w3.leg(a, b, target=o["name"], user_pref="fly", home=home)
            info.walk_length_m = None                   # the claw mission flies both legs (lands over / takes off with it)
            # landing_clear from World3D with target = the object: it may sit under the body, nothing else may be near
            st = replace(st, payload_kg=payload, grip_confirmed=payload > 0)
            d = decide(info, st, self.cfg, self.flags, rc)
            if d.mode != "fly":
                why = "; ".join(d.fly_blockers)
                return _answer("REFUSED", f"I can't {'fly to' if leg == 0 else 'fly back with'} {label}: {why}.")
            blocks.append(Block("fly", [{"x": b[0], "y": b[1], "end": "ground", "label": label if leg == 0 else "home"}],
                                alt_m=max(d.cruise_alt_m, fp.level if fp else 0.0), decision=d, info=info, forced_fly=True,
                                battery_before_pct=st.battery_pct, battery_after_pct=d.battery_after_fly_pct,
                                paths=[fp] if fp else []))
            st = replace(st, battery_pct=d.battery_after_fly_pct)
        alt = max(b.alt_m for b in blocks)
        return VLN4Plan(True, blocks=blocks, core=core, source="keyword",
                        summary=f"fetch {label}: fly at {alt:.2f} m, land over it, grab it, fly home "
                                f"(battery {state.battery_pct:.0f} -> {blocks[-1].battery_after_pct:.0f} %)",
                        fetch={"name": o["name"], "xy": oxy, "home": home, "alt_m": alt, "mass_kg": o["mass"],
                               "height_m": o["top"] - o.get("z0", 0.0)})

    def fetch_target(self, text, world):
        """The ONE object the user named, grounded and checked for the claw (no motion, no leg decision):
        -> (Gurdy 3.0 core plan, spoken label, ground-truth object) or an answered VLN4Plan (refusal / question).
        Shared by the VLN fetch (always flies) and the brain's fetch tool (walk / fly per leg, gurdy4_modes/brain)."""
        from .missions import CLAW_MISSION_FLAGS
        rc = self.rcfg
        off = [k for k in CLAW_MISSION_FLAGS if not self.flags.get(k)]
        if off:
            return _answer("CLAW_OFF", f"Picking things up is switched off (flags {', '.join(off)}).", source="keyword")
        refs = g3plan.mentions(text)
        if len(refs) != 1:
            return _answer("FETCH_WHAT", "Which one object should I pick up? Name exactly one.", source="keyword")
        rooms = g3plan.rooms_said(text, world)
        if len(rooms) == 1:
            refs[0]["in_room"] = rooms[0]               # "the red box in room C"
        core = g3plan.validate({"kind": "go", "steps": [{"action": "stop", "target": {"object": refs[0]}}], "avoid": []},
                               text, world)
        if not core.ok:
            return _answer(core.error, core.reply or "I could not understand which object.", core=core, source="keyword")
        lmid = core.waypoints[-1]["landmark"]["id"]
        lm = next(o for o in world.objects if o["id"] == lmid)
        label = core.waypoints[-1]["landmark"]["label"]
        o = next((g for g in self.w3.gt["objects"] if g["name"] == lm.get("name")), None)
        bad = self.claw_problem(o, label, lm["top"])
        return bad if bad is not None else (core, label, o)

    def claw_problem(self, o, label, top=None):
        """The claw checks on one ground-truth object -> an answered VLN4Plan, or None if the claw can fetch it."""
        rc = self.rcfg
        if o is None or not o.get("pickable"):
            return _answer("NOT_PICKABLE", f"{label[0].upper() + label[1:]} is not something my claw can pick up "
                                           f"({(top if top is not None else o['top']):.2f} m tall).", source="keyword")
        lim = rc["payload"]["limit_kg"]
        if o["mass"] > lim + 1e-9:
            return _answer("TOO_HEAVY", f"{label} weighs {o['mass'] * 1000:.0f} g, over my {lim * 1000:.0f} g flight limit.")
        grip = min(o["footprint"]["size"]) if "size" in o["footprint"] else 2 * o["footprint"]["r"]
        if grip > rc["claw"]["max_opening"] - 0.01:
            return _answer("TOO_BIG", f"{label} is {grip * 100:.0f} cm across; my claw opens {rc['claw']['max_opening'] * 100:.0f} cm.")
        if o.get("z0", 0.0) > 0.01:
            return _answer("NOT_ON_FLOOR", f"{label} is on the {o.get('on')}: I only pick up objects from the floor so far.")
        S = self.cfg["straddle"]                        # the manager's land-over rule, checked here BEFORE anything moves
        rad = max(o["footprint"].get("size", [0, 0])) / 2 * 1.42 if "size" in o["footprint"] else o["footprint"]["r"]
        if o["top"] - o.get("z0", 0.0) > S["max_object_height_m"] + 1e-9 or rad > S["max_object_radius_m"] + 1e-9:
            return _answer("TOO_TALL", f"{label} is {(o['top'] - o.get('z0', 0.0)) * 100:.1f} cm tall: I can only land over "
                                       f"and grab objects up to {S['max_object_height_m'] * 100:.1f} cm.")
        return None

    # ---------------------------------------------------------------- air grounding + per-block decisions
    def ground(self, core, ext, world, state, home=None) -> VLN4Plan:
        f, vc = self.cfg["flight"], self.vcfg
        clr = f["obstacle_clearance_m"]
        start_room = self.w3.room_of(state.x, state.y)
        avoid = set(core.avoid) - {start_room}        # Gurdy 3.0's rule: an avoided START room is only left (the shortest way)
        w3 = self.w3.with_avoid(avoid) if avoid else self.w3
        home = tuple(home) if home is not None else (state.x, state.y)
        wps = [w for w in core.waypoints if w["kind"] != "door"]
        byname = {o["id"]: o for o in world.objects}
        pts = []
        for k, w in enumerate(wps):
            lm = byname.get(w.get("landmark", {}).get("id")) if w.get("landmark") else None
            if k in ext["over"]:
                if lm.get("person"):
                    return _answer("PERSON", f"I never fly over or near a person ({f['person_min_distance_m']} m), so I won't "
                                             f"fly over {w['landmark']['label']}.")
                pts.append({"x": lm["x"], "y": lm["y"], "end": "air", "label": f"over {w['landmark']['label']}",
                            "top": lm["top"], "name": lm["name"]})
            elif k in ext["land"]:
                spot = self._landing_spot(w, lm, w3, world)
                if isinstance(spot, VLN4Plan):
                    return spot
                pts.append({"x": spot[0], "y": spot[1], "end": "ground", "label": f"land {'near ' if lm else 'in '}{w['label']}",
                            "land": True})
            else:
                spot = None
                if ext["mode"] == "fly" and k == len(wps) - 1:     # "fly to X": a landing spot if there is one (not forced)
                    spot = self._landing_spot(w, lm, w3, world)
                    spot = None if isinstance(spot, VLN4Plan) else spot
                spot = spot or self._ground_spot(w, lm, w3)
                if spot is None:
                    return _answer("NO_FREE_SPOT", f"There is no free spot on the floor for {w['label']} (Gurdy 3.0's point "
                                                   f"is on the {w3.surface(w['x'], w['y'])[1] or 'floor, but blocked'}).")
                pts.append({"x": spot[0], "y": spot[1], "end": "ground", "label": w["label"]})
                if ext["mode"] is None and k == len(wps) - 1 and not w3.landing_clear(*spot)[0]:
                    alt = self._landing_spot(w, lm, w3, world)      # used only if the spot cannot be walked to
                    if not isinstance(alt, VLN4Plan):
                        pts[-1]["alt_spot"] = alt
        # blocks: cut at ground points
        blocks, cur = [], []
        for p in pts:
            cur.append(p)
            if p["end"] == "ground":
                blocks.append(cur)
                cur = []
        if cur:
            return _answer("NO_LANDING_SPOT", "The route ends in the air: say where to land.")
        st = replace(state)
        pos = (state.x, state.y)
        out = []
        for bp in blocks:
            forced = any(p["end"] == "air" or p.get("land") for p in bp)
            b = self._block(bp, pos, st, w3, home, forced, ext["altitude_m"], said_mode=ext["mode"])
            if isinstance(b, VLN4Plan):
                return b
            out.append(b)
            st = replace(st, battery_pct=b.battery_after_pct)
            pos = (bp[-1]["x"], bp[-1]["y"])
        summary = "; ".join(f"{b.mode} " + (f"at {b.alt_m:.2f} m " if b.mode == "fly" else "") + " -> ".join(p["label"] for p in b.points)
                            + f" (battery {b.battery_before_pct:.0f} -> {b.battery_after_pct:.0f} %)" for b in out)
        return VLN4Plan(True, blocks=out, summary=summary, notes=list(core.notes))

    def _landing_spot(self, w, lm, w3, world):
        """A clear landing spot near the landmark (rings out to land_near_max_m) or in the room (from the room point)."""
        vc, f = self.vcfg, self.cfg["flight"]
        if lm is not None:
            if lm.get("person"):
                return _answer("PERSON", f"I never land within {f['person_min_distance_m']} m of a person, so not near "
                                         f"{w['landmark']['label']}.")
            cx, cy = lm["x"], lm["y"]
            cands = [(w["x"], w["y"])] + [(cx + r * math.cos(a), cy + r * math.sin(a)) for r in vc["land_near_rings_m"]
                                          for a in [2 * math.pi * i / 16 for i in range(16)]]
            cands = [c for c in cands if math.dist(c, (cx, cy)) <= vc["land_near_max_m"] + 1e-9]
            cands.sort(key=lambda c: (round(math.dist(c, (cx, cy)), 2), math.dist(c, (w["x"], w["y"]))))
        else:
            room = w["room"]
            cx, cy = w["x"], w["y"]
            cands = [(cx + r * math.cos(a), cy + r * math.sin(a)) for r in (0.0, 0.3, 0.6, 0.9, 1.2)
                     for a in [2 * math.pi * i / 12 for i in range(12)]]
            cands = [c for c in cands if w3.room_of(*c) == room]
        why = []
        for x, y in cands:
            ok, reason = w3.landing_clear(x, y)
            if ok:
                return (float(x), float(y))           # not rounded: a ring point can sit exactly on the clear radius
            why.append(reason)
        common = max(set(why), key=why.count) if why else "nothing checked"
        where = f"within {vc['land_near_max_m']} m of {w['landmark']['label']}" if lm else f"in {w['label']}"
        return _answer("NO_LANDING_SPOT", f"There is no clear landing spot {where} (most spots: {common}).")

    def _ground_spot(self, w, lm, w3):
        """Gurdy 3.0's point if it is floor the robot can stand on (walkable or landable), else the nearest such point round
        the landmark (its free-spot check knows rooms and objects, not World3D's holes / platforms)."""
        mask = w3.walk_mask()

        def ok(x, y):
            if w3.room_of(x, y) is None or w3.surface(x, y)[0] != "floor":
                return False
            i, j = w3._cell(x, y)
            return not mask[i, j] or w3.landing_clear(x, y)[0]
        if ok(w["x"], w["y"]):
            return (w["x"], w["y"])
        cx, cy = (lm["x"], lm["y"]) if lm is not None else (w["x"], w["y"])
        radii = (0.6, 0.8, 1.0) if lm is not None else (0.15, 0.3, 0.45, 0.6, 0.8, 1.0, 1.25)   # a room: round its point
        ring = [(cx + r * math.cos(a), cy + r * math.sin(a)) for r in radii for a in [2 * math.pi * i / 16 for i in range(16)]]
        ring = [c for c in ring if w3.room_of(*c) == w["room"] and ok(*c)]
        return min(ring, key=lambda c: (round(math.dist(c, (cx, cy)), 2), math.dist(c, (w["x"], w["y"])))) if ring else None

    def _fly_legs(self, pts, start, w3, level):
        mask = w3.fly_mask(level)
        legs, a = [], start
        for p in pts:
            path = w3.shortest(mask, a, (p["x"], p["y"]))
            if path is None:
                return None
            legs.append(w3._annotate(path, ignore=tuple(q["name"] for q in pts if q.get("name"))))
            a = (p["x"], p["y"])
        return legs

    @staticmethod
    def _walk(bp, start, w3):
        a, total, doors, paths = start, 0.0, [], []
        for p in bp:
            wp = w3.walk_path(a, (p["x"], p["y"]))
            if wp is None:
                return None, [], []
            paths.append(wp)
            total += wp.length
            doors += wp.doors
            a = (p["x"], p["y"])
        return total, doors, paths

    def _block(self, bp, start, st, w3, home, forced, alt_said, said_mode):
        f = self.cfg["flight"]
        clr, cap = f["obstacle_clearance_m"], w3.cap()
        overs = [p for p in bp if p["end"] == "air"]
        need = max([f["takeoff_altitude_m"]] + [p["top"] + clr for p in overs])
        walk_len, walk_doors, walk_paths = self._walk(bp, start, w3) if not overs else (None, [], [])
        if walk_len is None and bp[-1].get("alt_spot"):
            # walking there is impossible: end at a clear landing spot near the same landmark / in the same room instead
            ax, ay = bp[-1]["alt_spot"]
            bp[-1] = {**bp[-1], "x": ax, "y": ay}
        if alt_said is not None and (forced or said_mode == "fly"):
            if alt_said < self.vcfg["altitude_min_m"]:
                return _answer("TOO_LOW", f"{alt_said:.2f} m is too low to fly (min {self.vcfg['altitude_min_m']} m).")
            if alt_said + 1e-9 < need and overs:
                top = max(overs, key=lambda p: p["top"])
                return _answer("TOO_LOW", f"{alt_said:.2f} m would not clear {top['label'][5:]}: its top is {top['top']:.2f} m "
                                          f"and I keep {clr:.2f} m above obstacles ({need:.2f} m).")
            levels = [alt_said]
        else:
            levels = [lv for lv in FLY_LEVELS if lv >= need - 1e-9] or [need]
        if max(levels[0], need) > cap + 1e-9:
            what = f"you asked for {alt_said:.2f} m" if alt_said is not None and alt_said > need else \
                f"flying over {max(overs, key=lambda p: p['top'])['label'][5:]} needs {need:.2f} m"
            return _answer("ALTITUDE_CAP", f"I can't: {what}, above the {cap:.2f} m indoor altitude limit.")
        best = None
        for lv in levels:
            if lv > cap + 1e-9:
                continue
            legs = self._fly_legs(bp, start, w3, lv)
            if legs is None:
                continue
            t = sum(lg.length for lg in legs) / self.rcfg["speeds"]["fly_mps"] + 2 * lv / self.rcfg["speeds"]["climb_mps"]
            if best is None or t < best[0]:
                best = (t, lv, legs)
        door_w = {k: v["width"] for k, v in w3.gt["doors"].items()}
        end = (bp[-1]["x"], bp[-1]["y"])
        hp = w3.walk_path(end, home) if math.dist(end, home) > 0.05 else None
        home_m = (hp.length if hp else None) if math.dist(end, home) > 0.05 else 0.0
        lv = best[1] if best else None
        info = LegInfo(
            walk_length_m=walk_len,
            fly_length_m=sum(lg.length for lg in best[2]) if best else None,
            walk_min_width_m=min([door_w[d] for d in walk_doors] or [10.0]),
            fly_min_width_m=min([door_w[d] for lg in best[2] for d in lg.doors] or [10.0]) if best else 10.0,
            fly_obstacle_top_m=max([lv - clr] + [lg.obstacle_top_m for lg in best[2]]) if best else 0.0,
            fly_ceiling_m=w3.ceiling_m,
            fly_min_person_dist_m=min(lg.min_person_m for lg in best[2]) if best else 1e9,
            landing_clear=w3.landing_clear(*end)[0],
            user_pref="fly" if forced else said_mode,
            home_walk_m=home_m)
        d = decide(info, st, self.cfg, self.flags, self.rcfg)
        label = " -> ".join(p["label"] for p in bp)
        if d.mode is None or (forced and d.mode != "fly"):
            why = "; ".join(d.fly_blockers) if forced else "; ".join(d.reasons)
            return _answer("REFUSED", f"I can't {'fly ' + label if forced else 'get to ' + label}: {why}.")
        after = d.battery_after_fly_pct if d.mode == "fly" else d.battery_after_walk_pct
        return Block(d.mode, bp, alt_m=(max(d.cruise_alt_m, lv) if d.mode == "fly" else None), decision=d, info=info,
                     forced_fly=forced, battery_before_pct=st.battery_pct, battery_after_pct=after,
                     paths=best[2] if d.mode == "fly" else walk_paths)


# ------------------------------------------------------------------ execution on the mode manager
def vln_mission(ctx, plan: VLN4Plan):
    """A Mission for a valid plan: each block re-decided with the battery at ITS start (RouteMission rule)."""
    from .missions import FlyTo, Land, Mission, Result, Takeoff, WaitStable, WalkTo

    class VLNMission(Mission):
        def __init__(self):
            super().__init__(ctx, [], "vln")
            self.blocks = list(plan.blocks)
            self.decisions = []

        def _plan_block(self):
            if not self.blocks:
                return False
            b = self.blocks.pop(0)
            mm = self.ctx.mm
            d = decide(b.info, mm.robot.state(), mm.cfg, mm.flags, mm.rcfg)
            self.decisions.append(d)
            self._note(f"decision: {d.mode} ({'; '.join(d.reasons)})")
            if d.mode is None or (b.forced_fly and d.mode != "fly"):
                self._fail("refused: " + "; ".join(d.fly_blockers if b.forced_fly else d.reasons))
                return False
            # follow World3D's path (its corners), never a straight line through a wall; the planned mode's paths only
            route = route_points(b) if d.mode == b.mode else [(p["x"], p["y"]) for p in b.points]
            if d.mode == "walk":
                self.steps += [WalkTo(x, y) for x, y in route]
            else:
                alt = max(d.cruise_alt_m, b.alt_m or 0.0)
                self.steps += [WaitStable(), Takeoff(alt)] + [FlyTo(x, y, alt) for x, y in route] + \
                    [Land(b.points[-1]["x"], b.points[-1]["y"])]
            return True

        def start(self):
            if not self.ctx.mm.flags.get(self.flag):
                self.status, self.reason = "failed", f"flag {self.flag} is off"
                return Result(False, reason=self.reason)
            self.status = "running"
            if self._plan_block():
                self._next()
            return Result(self.status == "running", reason=self.reason)

        def _next(self):
            if self.i + 1 >= len(self.steps) and self.status == "running":
                if not self._plan_block():
                    if self.status == "running":
                        self.i = len(self.steps)
                        self.status = "done"
                        self._note("mission done")
                    return
            super()._next()

    if not plan.ok:
        raise ValueError(f"no mission for a plan that is not ok ({plan.code})")
    if plan.fetch is not None:
        from .missions import claw_mission
        fe = plan.fetch
        return claw_mission(ctx, fe["name"], fe["xy"], fe["home"], fe["alt_m"], obj_height_m=fe.get("height_m"))
    return VLNMission()


def corners(points, eps=0.05):
    """Douglas-Peucker on a grid path: the corner points (first and last kept)."""
    pts = [tuple(p) for p in points]
    if len(pts) <= 2:
        return pts
    (ax, ay), (bx, by) = pts[0], pts[-1]
    L = math.hypot(bx - ax, by - ay) or 1e-9
    dists = [abs((bx - ax) * (ay - y) - (ax - x) * (by - ay)) / L for x, y in pts[1:-1]]
    k = max(range(len(dists)), key=dists.__getitem__)
    if dists[k] <= eps:
        return [pts[0], pts[-1]]
    return corners(pts[:k + 2], eps)[:-1] + corners(pts[k + 1:], eps)


def route_points(b: Block):
    """The block's waypoints with the path corners in between: [(x, y)], ending at each planned point."""
    out = []
    for p, path in zip(b.points, b.paths or [None] * len(b.points)):
        if path is not None:
            out += [c for c in corners(path.points)[1:-1]]
        out.append((p["x"], p["y"]))
    return out


def plan_json(p: VLN4Plan) -> str:
    """Compact JSON of a plan for logs / the agent."""
    return json.dumps({"ok": p.ok, "code": p.code, "reply": p.reply, "source": p.source, "summary": p.summary,
                       "blocks": [{"mode": b.mode, "alt_m": b.alt_m, "points": [(round(q["x"], 2), round(q["y"], 2), q["end"], q["label"])
                                                                             for q in b.points],
                                   "battery": [round(b.battery_before_pct, 1), round(b.battery_after_pct, 1)],
                                   "reasons": b.decision.reasons} for b in p.blocks]})
