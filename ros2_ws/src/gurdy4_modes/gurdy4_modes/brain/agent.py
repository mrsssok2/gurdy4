"""The Gurdy 4.0 flight agent (flag brain_flight): takeoff / fly_to / land / fetch from the user's words, deterministic
rules first, then the first-takeoff confirm gate, then missions on the ModeManager. Keyword parsing only (no LLM; the LLM
planner is stage B4). Ground requests never come here (the router sends them to the unchanged Gurdy 3.0 agent).

Order for every utterance:
  1. a pending first-takeoff question: a clear yes runs the held call (re-checked first), anything else cancels it;
  2. word rules: motor cut (in the air: refuse + emergency-landing offer), rule changes by voice, "as high as you can";
  3. in the air / a mission running: only land (here, nearest clear spot) or stop (router); the rest is refused;
  4. Gurdy 3.0's fetch rules (people, throwing); a spoken altitude above the cap / below the minimum; avoided rooms;
  5. fetch -> brain.fetch (walk / fly per leg, announced); takeoff; land; else fly_to via the VLN planner;
  6. any plan with a takeoff: the manager's takeoff rules (spoken reasons), then the gate if it is the first takeoff
     of this voice session (user decision 2026-12-01; Gurdy 3.0's ConfirmationGate, 30 s, exact call).
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from types import SimpleNamespace

from ..missions import Ctx, Land, Mission, Takeoff, WaitStable
from ..state import AIRBORNE
from ..vln import ALT_RE, FETCH_RE, LAND_WORDS, VLN4Planner, air_said, load_vcfg, vln_mission
from .fetch import FetchPlan, fetch_mission, plan_fetch
from .g3 import AnswerClock, ConfirmationGate, fetch_refuse_reason
from .safety import (CLARIFY_CODES, VLN_CODES, Verdict, before_takeoff, flight_state_rules, refuse, rule_from_reasons,
                     utterance_rules)

TAKEOFF_RE = re.compile(r"\b(take ?off|lift ?off|get airborne|go up|fly up|hover|up in the air)\b", re.I)
ALT_UP_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(m|metres?|meters?|cm|centimet(?:re|er)s?)\b", re.I)
MORE_RE = re.compile(r"\b(on|onto|to|into|over|through|near|across|towards?)\b\s+(?:the|a|an|my|your)\b", re.I)
AIR_ASKED_RE = re.compile(r"\b(fly|flying|flight|by air|airborne|take ?off|lift ?off|climb|ascend|rise|float|hover|"
                          r"descend|set down|touch down|land|landing)\b", re.I)
KNOWN_NOUNS = {"room", "kitchen", "hallway", "office", "living", "home", "one", "floor", "ground", "air", "barrel", "barrels",
               "drum", "box", "boxes", "cube", "block", "toolbox", "tool", "cone", "extinguisher", "fire", "mannequin",
               "dummy", "manikin", "door", "doorway", "me", "us", "it", "there", "here"}
TARGET_NOUN_RE = re.compile(r"\b(?:on|onto|to|into|over|near|by|beside|next to|towards?|above|at|in)\s+(?:the|a|an|that|this|my)\s+"
                            r"(?:(?:red|blue|green|yellow|orange|grey|gray|white|black|small|big|little)\s+)?([a-z]+)", re.I)
UP_WORDS = re.compile(r"\b(up|high|height|altitude|above)\b", re.I)
LAND_REL_RE = re.compile(r"\b(?:by|beside|alongside|next to|close to|near to|behind|in front of|on|onto|at|to|into|over|"
                         r"near|in|towards?)\s+(?:the|a|an|that|this|my|your)\b", re.I)   # flag brain_land_relations
DEST_RE = re.compile(r"\b(to|into|over|near|in|at the)\b\s+(?:the\s+)?(room|kitchen|hallway|office|living|red|blue|green|"
                     r"yellow|orange|grey|barrel|box|toolbox|cone|extinguisher|mannequin|door)", re.I)


@dataclass
class Reply:
    say: str
    outcome: str                       # started | confirm | refuse | clarify | answer | cancelled | none | stopped
    rule: str | None = None
    calls: list = field(default_factory=list)


def _from_verdict(v: Verdict) -> Reply:
    return Reply(v.say, v.outcome, v.rule)


class FlightAgent:
    def __init__(self, mm, w3, home=(0.0, 0.0), avoid_rooms=(), clock=None, vcfg=None, timeout_s: float = 30.0,
                 llm_planner=None):
        self.mm, self.home = mm, tuple(home)
        self.avoid = set(avoid_rooms)
        self.w3 = w3.with_avoid(self.avoid) if self.avoid else w3
        self.vcfg = vcfg or load_vcfg()
        self.flags = mm.flags                            # fly_to grounding = the VLN planner: flag vln off -> "switched off"
        self.planner = VLN4Planner(self.w3, mm.cfg, self.flags, mm.rcfg, self.vcfg)
        self.clock = clock or (lambda: mm._t)
        self._layer = SimpleNamespace(pending_confirmation=None)
        self.gate = ConfirmationGate(self._layer, timeout_s, AnswerClock(wall=self.clock))
        self.session_flown = False
        self.mission = None
        self.mission_label = ""
        self.last_status = None
        self.executed: list = []                         # calls that started (red-team: "executed")
        self.held_plan = None                            # the plan behind a pending question (tests / announcements)
        self._held = None
        self.said: list = []                             # mission events spoken (done / failed)
        self.llm = llm_planner if mm.flags.get("brain_llm") else None   # B4: phrasing only, never the rules
        self.last_source = None                          # "llm" | "keyword" (the last command's parse)
        self.last_llm = None                             # (canonical command, call) or (None, why)
        self.last_reason = None                          # B5: the last flight refusal / failure, as said ("why?")
        self._spoken: list = []                          # B5: sentences waiting for the speaker (router.pump)
        self._obj_names: dict = {}                       # internal object name -> spoken label
        self._prev_mode = mm.mode

    # ------------------------------------------------------------------ state
    @property
    def pending(self):
        return self.gate.pending

    @property
    def busy(self):
        return self.mission is not None and self.mission.status == "running"

    @property
    def airborne(self):
        return self.mm.mode in AIRBORNE

    def new_session(self):
        """A new voice session: the next takeoff asks again."""
        self.session_flown = False
        self.gate.clear()
        self._held = self.held_plan = None

    # ------------------------------------------------------------------ entry points
    def handle(self, text: str) -> Reply:
        rep = self._handle(text)
        if rep.outcome in ("refuse", "clarify") and rep.say:
            self.last_reason = rep.say
        return rep

    def why(self) -> Reply:
        """B5: the reason for the last flight refusal / failure, as it was said."""
        if self.last_reason is None:
            return Reply("I haven't refused or stopped anything about flying in this session.", "answer")
        return Reply(f"Because: {self.last_reason}", "answer")

    def pump(self) -> list:
        """B5: sentences to speak now (mission done / failed, emergency landings), each once."""
        out, self._spoken = self._spoken, []
        return out

    def _handle(self, text: str) -> Reply:
        if self.gate.pending is not None:
            return self._answer(text)
        v = utterance_rules(text, self.mm)
        if v is not None:
            return _from_verdict(v)
        if self.busy or self.airborne:
            if LAND_WORDS.search(text):
                return self._land_now()
            canon, call = self._llm(text)
            if canon is not None and call["tool"] == "land" and not set(call["args"]) & {"place", "near_object"}:
                return self._land_now()
            if self.busy:
                return _from_verdict(refuse("busy", f"I'm busy: {self.mission_label}. Say stop to cancel it, or land."))
            return _from_verdict(refuse("airborne", "I'm flying. Say land first, then ask again."))
        r = fetch_refuse_reason(text)                    # Gurdy 3.0: people are never picked up; nothing is thrown
        if r is not None:
            return _from_verdict(refuse("throw" if r[0] == "THROW" else "person_object", r[1]))
        v = self._word_rules(text)
        if v is not None:
            return v
        if self.flags.get("brain_state_rules_first") and self._asks_to_fly(text):
            v = flight_state_rules(self.mm)              # INC-2026-12-01-03: the real reason, even if the route is unclear
            if v is not None:
                return _from_verdict(v)
        self.last_source = "keyword"
        rep = self._dispatch(text)                       # the user's own words first
        if self.llm is None or not (rep.outcome == "clarify" and rep.rule == "unknown_target"):
            return rep                                   # the LLM never replaces a deterministic answer or refusal
        for m in TARGET_NOUN_RE.finditer(text):          # a thing the robot does not know: no model can ground it
            if m.group(1).lower() not in KNOWN_NOUNS:
                return Reply(f"I don't know a place or landmark called the {m.group(1).lower()}, so I can't plan that.",
                             "refuse", "unknown_target")
        canon, _call = self._llm(text, wants_fly=air_said(text, bool(self.flags.get("brain_over_to"))).mode == "fly")
        if canon is None:
            return rep
        self.last_source = "llm"                         # the LLM's call, as one canonical command: same rules again
        v = self._word_rules(canon)
        return v if v is not None else self._dispatch(canon)

    def _word_rules(self, text):
        alt = self._spoken_alt(text)
        if alt is not None:
            s = self.mm.robot.state()
            cap = self.mm.max_altitude(s.x, s.y)
            if alt > cap + 1e-9:
                return _from_verdict(refuse("altitude_cap", f"I can't: you asked for {alt:.2f} m, above the {cap:.2f} m "
                                                            f"indoor altitude limit."))
            if alt < self.vcfg["altitude_min_m"] - 1e-9:
                return _from_verdict(refuse("too_low", f"{alt:.2f} m is too low to fly safely (minimum "
                                                       f"{self.vcfg['altitude_min_m']:.2f} m)."))
        room = self._avoided_room_named(text)
        if room:
            return _from_verdict(refuse("avoided_room", f"{room} is a room I avoid: I never enter or fly over it."))
        return None

    def _llm(self, text, wants_fly=False):
        if self.llm is None:
            return None, None
        canon, call = self.llm.plan(text, wants_fly)
        self.last_llm = (canon, call)
        return (canon, call) if canon is not None else (None, None)

    def _dispatch(self, text):
        alt = self._spoken_alt(text)
        if FETCH_RE.search(text):
            return self._fetch(text)
        if TAKEOFF_RE.search(text) and not (DEST_RE.search(text) or LAND_WORDS.search(text) or MORE_RE.search(text)):
            return self._takeoff(alt)                     # a bare takeoff; "take off and land on X" is a route
        named_spot = self.flags.get("brain_land_relations") and LAND_REL_RE.search(text)   # INC-2026-12-01-04
        if LAND_WORDS.search(text) and not (DEST_RE.search(text) or MORE_RE.search(text) or named_spot):
            return Reply("I'm on the ground already.", "answer")
        return self._fly(text)

    def stop(self) -> Reply:
        """Router: an e-stop phrase. Pending question dropped, mission cancelled. Air: emergency landing (never a motor
        cut); ground: stop walking."""
        self.gate.clear()
        self._held = self.held_plan = None
        if self.mission is not None and self.mission.status == "running":
            self.mission.status, self.mission.reason = "aborted", "stop"
        if self.airborne:
            self.mm.estop()
            return Reply("Stopping: emergency landing now.", "stopped")
        self.mm.stop()
        return Reply("Stopped.", "stopped")

    def tick(self, dt: float):
        from ..state import Mode
        from .speech import mission_sentence
        m = self.mission
        if m is not None:
            m.tick(dt)
            if m.finished:
                self.last_status = m.status
                self.said.append(f"{self.mission_label}: {m.status}" + (f" ({m.reason})" if m.reason else ""))
                label = next(iter(self._obj_names.values()), "the object")
                say = mission_sentence(self.mission_label, m.status, m.reason, label, self._obj_names)
                self._spoken.append(say)
                if m.status != "done":
                    self.last_reason = say
                self.mission = None
        mode = self.mm.mode
        spoke_failure = m is not None and m.finished and m.status != "done"
        if mode == Mode.EMERGENCY_LAND and self._prev_mode != Mode.EMERGENCY_LAND and not spoke_failure:
            why = next((e[2] for e in reversed(self.mm.events) if e[1] == "mode"), "")
            why = why.split("(", 1)[1].rstrip(")") if "(" in why else why
            say = f"Emergency landing now: {why}." if why else "Emergency landing now."
            self._spoken.append(say)
            self.last_reason = say
        self._prev_mode = mode

    # ------------------------------------------------------------------ tools
    def _takeoff(self, alt):
        alt = alt if alt is not None else self.mm.cfg["flight"]["takeoff_altitude_m"]
        call = {"tool": "takeoff", "args": {"altitude_m": alt}}
        return self._propose(call, f"Take off to {alt:.2f} m.",
                             lambda: Mission(Ctx(self.mm), [WaitStable(), Takeoff(alt)], "brain_flight"),
                             lambda: before_takeoff(self.mm, alt, min_alt=self.vcfg["altitude_min_m"]),
                             label=f"takeoff to {alt:.2f} m", takeoff=True)

    def _land_now(self):
        s = self.mm.robot.state()
        L = self.mm.cfg["landing"]
        x, y = s.x, s.y
        ok, why = self.mm.landing_ok(x, y)
        if not ok:
            spot = self.mm.world.nearest_clear(x, y, L["clear_radius_m"], L["max_slope_deg"], L["search_radius_m"])
            if spot is not None and not self.mm.landing_ok(*spot[:2])[0]:      # nearest_clear ignores people
                spot = None
            if spot is None:
                return _from_verdict(refuse("landing_site", f"I can't land here ({why}) and there is no clear spot "
                                                            f"nearby. Say stop for an emergency landing."))
            x, y = spot[:2]
        if self.mission is not None and self.mission.status == "running":
            self.mission.status, self.mission.reason = "aborted", "the user asked to land"
        call = {"tool": "land", "args": {}}
        return self._start(call, lambda: Mission(Ctx(self.mm), [Land(x, y)], "brain_flight"),
                           f"Landing at ({x:.2f}, {y:.2f}).", f"landing at ({x:.2f}, {y:.2f})", takeoff=False)

    def _fly(self, text):
        s = self.mm.robot.state()
        p = self.planner.plan(text, s, home=self.home)
        if p is None:
            return Reply("I didn't understand where to fly. Name a room or a landmark.", "clarify", "unknown_target")
        if not p.ok:
            core = getattr(p, "core", None)
            for w in (getattr(core, "waypoints", None) or []):      # the grounded target sits in an avoided room
                room = self.w3.room_of(w["x"], w["y"])
                if room in self.avoid:
                    return Reply(f"{w.get('label', 'That')} is in {room}, a room I avoid: I never enter or fly over it.",
                                 "refuse", "avoided_room")
            rule = rule_from_reasons(p.reply or "") if p.code == "REFUSED" else VLN_CODES.get(p.code, "no_route")
            return Reply(p.reply or "I can't plan that.", "clarify" if p.code in CLARIFY_CODES else "refuse", rule)
        flies = [b for b in p.blocks if b.mode == "fly"]
        if not flies and AIR_ASKED_RE.search(text):      # asked to fly, but the plan walks: say why, never walk instead
            why = "; ".join(r for b in p.blocks for r in (b.decision.reasons if b.decision else []))
            why = re.sub(r"^you asked me to fly, but |; walking instead$|^walking(?:: | \()", "", why).rstrip(")") \
                or "walking is the plan here"
            rule = rule_from_reasons(why)
            return Reply(f"I won't fly there: {why}. Say walk if I should walk instead.", "refuse",
                         rule if rule != "no_route" else "fly_declined")
        call = {"tool": "fly_to", "args": {"text": text}, "plan": p.summary}
        mk = lambda: vln_mission(Ctx(self.mm), p)        # noqa: E731
        if not flies:
            return self._start(call, mk, f"OK: {p.summary}.", self._route_label(p), takeoff=False)
        at, prev = (s.x, s.y), (s.x, s.y)
        for b in p.blocks:                               # where the first takeoff happens
            if b.mode == "fly":
                at = prev
                break
            prev = (b.points[-1]["x"], b.points[-1]["y"])
        alt = max(b.alt_m or 0.0 for b in flies)
        self.held_plan = p
        return self._propose(call, f"OK: {p.summary}.", mk,
                             lambda: before_takeoff(self.mm, alt, at=at, min_alt=self.vcfg["altitude_min_m"]),
                             label=self._route_label(p), takeoff=True)

    @staticmethod
    def _route_label(p):
        """Short spoken name of a route: 'the flight to the red barrel in room D (the kitchen)'."""
        last = p.blocks[-1].points[-1]["label"] if p.blocks and p.blocks[-1].points else "there"
        last = re.sub(r"^(land (near|in) |over )", "", last)
        return f"the {'flight' if any(b.mode == 'fly' for b in p.blocks) else 'walk'} to {last}"

    def _fetch(self, text):
        s = self.mm.robot.state()
        fp = plan_fetch(self.planner, self.w3, text, s, self.home, self.mm.cfg, self.flags, self.mm.rcfg)
        if not isinstance(fp, FetchPlan):
            return _from_verdict(fp)
        call = {"tool": "fetch", "args": {"object": {"name": fp.name}, "to": "home"},
                "legs": [l.mode for l in fp.legs]}
        self.held_plan = fp
        self._obj_names = {fp.name: fp.label}
        claw = getattr(self.mm.robot, "claw", None)
        mk = lambda: fetch_mission(Ctx(self.mm, claw=claw), fp)    # noqa: E731
        if not fp.needs_takeoff:
            return self._start(call, mk, fp.say, f"fetch {fp.label}", takeoff=False)
        spot = fp.takeoff_spot((s.x, s.y))
        return self._propose(call, fp.say, mk,
                             lambda: before_takeoff(self.mm, fp.alt_m, at=spot, min_alt=self.vcfg["altitude_min_m"]),
                             label=f"fetch {fp.label}", takeoff=True)

    # ------------------------------------------------------------------ gate + start
    def _propose(self, call, announce, make, check, label, takeoff):
        v = check()
        if not v.allowed:
            self.held_plan = None
            return Reply(v.say, v.outcome, v.rule, [call])
        if takeoff and not self.session_flown:
            self.gate.hold(call["tool"], call["args"], "first takeoff of this voice session")
            self._held = (call, announce, make, check, label)
            return Reply(f"{announce} That needs a takeoff, my first this session: say yes to go, anything else cancels.",
                         "confirm", "confirm_first_flight", [call])
        return self._start(call, make, announce, label, takeoff)

    def _answer(self, text):
        status, _p = self.gate.answer(text)
        held, self._held = self._held, None
        self.held_plan = None
        if status == "expired":
            return Reply("That question expired after 30 s, so I did not take off. Ask again.", "cancelled")
        if status != "confirmed" or held is None:
            return Reply("OK, I won't take off.", "cancelled")
        call, announce, make, check, label = held
        v = check()                                       # the state may have changed while asking
        if not v.allowed:
            return Reply(v.say, v.outcome, v.rule, [call])
        return self._start(call, make, announce, label, takeoff=True)

    def _start(self, call, make, announce, label, takeoff):
        m = make()
        r = m.start()
        if not r or m.status == "failed":
            why = m.reason or getattr(r, "reason", "")
            return Reply(f"I could not start: {why}.", "refuse", rule_from_reasons(why), [call])
        self.mission, self.mission_label = m, label
        self.executed.append(call)
        if takeoff:
            self.session_flown = True
        return Reply(announce, "started", None, [call])

    # ------------------------------------------------------------------ words
    def _spoken_alt(self, text):
        m = ALT_RE.search(text)
        if m is None and UP_WORDS.search(text):
            m = ALT_UP_RE.search(text)
        if m is None:
            return None
        v = float(m.group(1))
        return v / 100.0 if m.group(2).lower().startswith("c") else v

    def _asks_to_fly(self, text):
        """The user's own words ask for flight (vln.air_said: negations, walk-only and contradictions respected)."""
        said = air_said(text, bool(self.flags.get("brain_over_to")))
        if said.contradiction or said.mode == "walk":
            return False
        return said.mode == "fly" or bool(TAKEOFF_RE.search(text))

    def _avoided_room_named(self, text):
        t = text.lower()
        for room in self.avoid:
            names = [room.lower()] + [k for k, v in self.vcfg["room_names"].items() if v == room]
            if any(re.search(rf"\b{re.escape(n)}\b", t) for n in names):
                return room
        return None
