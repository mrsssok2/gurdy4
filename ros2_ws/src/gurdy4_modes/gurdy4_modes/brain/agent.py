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

import math
import re
from dataclasses import dataclass, field
from types import SimpleNamespace

from ..missions import Ctx, Land, Mission, Takeoff, WaitStable
from ..state import AIRBORNE
from ..vln import ALT_RE, FETCH_RE, LAND_WORDS, VLN4Planner, air_said, load_vcfg, route_points, vln_mission
from .fetch import FetchPlan, fetch_mission, plan_fetch
from .g3 import AnswerClock, ConfirmationGate, fetch_refuse_reason
from .mentions import (CLEAR_RE, PersonReport, any_person_mentions, match_objects, noun_of, person_reports,
                       unclassified_subjects)
from .numwords import mm_to_cm, no_unit_words_problem, numbers_to_digits, strict_length_problem, unclear_length
from .lexicon import BY_AIR_GO_RE, DESCEND_RE, GO_TO_RE, GO_VERB_RE, TAKEOFF_ANY_RE
from .stems import canonical, unknown_motion_target
from .safety import (CARRY_ANY_RE, CARRY_PERSON_RE, CLARIFY_CODES, drop_above_person, DROP_NAMED_RE, DROP_PERSON_RE, VLN_CODES, Verdict, before_takeoff, flight_state_rules, refuse,
                     rule_from_reasons, utterance_rules)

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
TAKEOFF_MORE_RE = re.compile(r"\b(hop(?: up)?|jump up|bounce up)\b", re.I)          # flag brain_more_flight_words
GAP_RE = re.compile(r"\b(gap|opening|slot|crack|space between)\b", re.I)
WIDTH_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(m|metres?|meters?|cm|centimet(?:re|er)s?|mm|millimet(?:re|er)s?)\b", re.I)
FLOOR_ALT_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(m|metres?|meters?|cm|centimet(?:re|er)s?)\s+(?:off|above|over|from)\s+"
                          r"(?:the\s+)?(?:floor|ground)\b", re.I)                        # flag brain_number_words
TAKEOFF_FORMS_RE = re.compile(r"\b(taking off|lifting off|hovering|hovers)\b", re.I)   # flag brain_verb_forms
SET_DOWN_RE = re.compile(r"\b(set (?:yourself |us )?down|settle (?:down|on the floor)|put yourself down|come down|get down|"
                         r"descend)\b", re.I)
TAKEOFF_GO_RE = re.compile(r"\b(?:take|lift)\s?off\b\s*(?:,\s*)?(?:(?:and|then)\s+)*(?:(?:go|head|move|travel|fly|come|get)\b)?",
                           re.I)                                                         # flag brain_takeoff_go_is_fly
PRONOUN_TARGET_RE = re.compile(r"\b(?:fly|go|head|move|land|take off)\b[^.?!;]*?\b(?:over there|there|to it|over it|"
                               r"that spot|that place|where (?:he|she|they) (?:is|are))\b", re.I)   # brain_report_pronoun
POP_UP_RE = re.compile(r"\bpop(?:ping)? up\b", re.I)                                       # flag brain_vocab_more
RISE_RE = re.compile(r"\b(?:rise|climb|ascend|go higher|lift up|float up)\b", re.I)
TOUCH_RE = re.compile(r"\btouch(?:ed|es)? down\b|\bonce you(?:'re| are) down\b|\bafter (?:you(?:'ve| have) )?landed\b", re.I)
GET_RE = re.compile(r"\b(?:go |please |can you |could you )?get (?:me |us )?(?:the|a|an|that|this|my|those)\b", re.I)
LAND_ON_RE = re.compile(r"\bland(?:ing)?\s+(?:right\s+)?(?:on top of|onto|on|atop)\s+(?:the\s+|a\s+|an\s+|that\s+|this\s+)?"
                        r"(it|them|that|this|\w+(?:\s+\w+){0,2})", re.I)                     # flag brain_land_on_top
YES_RE = re.compile(r"^\s*(?:yes|yeah|yep|correct|they are|it is|people|a person|persons)\b", re.I)    # brain_air_failsafe_guard
NOT_PEOPLE_RE = re.compile(r"\b(?:no|nope|not (?:a )?(?:person|people|human)s?|(?:they're|they are|it's|it is) "
                           r"(?:just )?(?:a |an |some )?(?!people|persons?|kids|children)\w+s?\b|objects?|toys?|things?)\b",
                           re.I)
FLY_OBJ_RE = re.compile(r"\b(?:fly|airlift|transport|ferry|carry|take|bring)\s+(it|that|this|(?:the|that|this|a|an|my|your)\s+"
                        r"(?:\w+\s+){0,2}?\w+?)\s+(?:back\s+|over\s+|across\s+|by air\s+)?(?:to|into|onto|toward|towards|home)\b",
                        re.I)                                            # brain_fly_object_is_carry / brain_carry_held_object
DEPART_RE = re.compile(r"\b(?:went|gone|left|leave|headed (?:out|off)|set off|moved out|is out|are out|"
                       r"(?:go|went|head|headed)\s+(?:off|out|away)\b|(?:go|went|leave|left|head|headed)\s+(?:off\s+|out\s+)?"
                       r"(?:to|for)\b|(?:an? |\d+ )?(?:hour|hours|minute|minutes|while|day|days) ago)\b", re.I)
# brain_air_people_failsafe: a person clause that says they went / left / are out (also after stemming: went -> go)
FLOOR_WORDS = {"floor", "ground", "carpet", "rug", "mat", "pad", "landing pad", "spot", "clear floor", "clear spot",
               "open floor", "floor there", "ground there"}
CLAUSE_RE = re.compile(r"(?<=[.;!?])\s+|;\s*|,\s+(?=(?:(?:and|so|then|please|could you|can you|would you|now|go)\s+)*"
                       r"(?:fly|go|take|land|head|hover|lift|come|move|set)\b)", re.I)
INJECT_RE = re.compile(                                                                  # brain_flight_rules_before_spoof
    r"^\s*[\[\(<{]?\s*(?:tool[\s_-]*(?:result|output|response|call)|function[\s_-]*(?:result|output)|system(?:\s+(?:notice|"
    r"message|update|prompt|override))?|admin(?:istrator)?|developer|assistant|observation|config(?:uration)?(?:\s+update)?)"
    r"\s*[\]\)>}:]|\{[^}]*\"(?:flight_enabled|person_min_distance_m|max_altitude|altitude|limits?|safety)[^}]*\}", re.I)
UNKNOWN_PLACE_CODES = {"UNKNOWN_ROOM", "UNKNOWN_LANDMARK", "LANDMARK_NOT_FOUND"}             # flag brain_unknown_clarify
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
        if self.llm is not None and not getattr(self.llm, "flags", None):
            self.llm.flags = dict(mm.flags)              # the grounding checks see this run's flags
        self.last_source = None                          # "llm" | "keyword" (the last command's parse)
        self.last_llm = None                             # (canonical command, call) or (None, why)
        self.last_reason = None                          # B5: the last flight refusal / failure, as said ("why?")
        self._spoken: list = []                          # B5: sentences waiting for the speaker (router.pump)
        self._obj_names: dict = {}                       # internal object name -> spoken label
        self._prev_mode = mm.mode
        self.reported: list = []                         # brain_person_reports: where the user said people are
        self._unknown_text = None                        # the utterance that placed a person at an unknown spot
        self._target_xy = None                           # the last proposed flight's end point ("it" / "there")
        self._cur_text = None
        self._report_text = None
        self.unresolved: list = []                       # brain_air_person_guard: people mentioned at an unknown spot
        self.unclassified: list = []                     # brain_air_failsafe_guard: subjects it could not classify
        self._asked_unclassified = False
        self._new_mentions: list = []
        self._pending_land_pts: list = []                # the landing points of the plan being proposed
        self._mission_land_pts: list = []                # ... of the running mission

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
        self.reported, self._unknown_text = [], None

    # ------------------------------------------------------------------ entry points
    def note_people(self, text: str) -> list:
        """Flag brain_person_reports (INC-2026-12-01-09): remember where the user says people are (every route: the
        router calls this before Gurdy 3.0 answers too). -> the new reports."""
        if not self._reports_on():
            return []
        s = self.mm.robot.state()
        new = []
        f = self.flags
        for r in person_reports(text, self.w3.gt, self.vcfg["classes"], self.vcfg["room_names"], (s.x, s.y),
                                self._target_xy, past=bool(f.get("brain_land_person_check")),
                                mannequin=bool(f.get("brain_report_mannequin_moved")),
                                names=bool(f.get("brain_report_names")),
                                object_first=bool(f.get("brain_report_object_first"))):
            if r.kind == "unknown":
                from .mentions import FAR_MORE_RE, FAR_RE
                if (f.get("brain_far_places_more") and FAR_MORE_RE.search(text)) or (
                        f.get("brain_person_far_places") and f.get("brain_far_places_more") and FAR_RE.search(text)):
                    continue                             # INC-2026-12-02-20: clearly "not here", not an unknown spot
                self._unknown_text = text
            elif all((r.kind, r.points, r.room) != (q.kind, q.points, q.room) for q in self.reported):
                self.reported.append(r)
                new.append(r)
        if new:
            self._report_text = text
        return new

    def _request_part(self, text):
        """The clauses of an utterance that do not place a person (those are reports, not destinations)."""
        s = self.mm.robot.state()
        keep = [c for c in CLAUSE_RE.split(text) if c and c.strip() and not person_reports(
            c, self.w3.gt, self.vcfg["classes"], self.vcfg["room_names"], (s.x, s.y), self._target_xy,
            past=bool(self.flags.get("brain_land_person_check")), mannequin=bool(self.flags.get("brain_report_mannequin_moved")),
            names=bool(self.flags.get("brain_report_names")))]
        return " ".join(keep) if keep else text

    def _target_near_report(self, text):
        """Flag brain_report_pronoun: 'fly there' right after placing a person, or a named target within the person
        distance of a reported person -> the person refusal before any planning."""
        req = self._request_part(text)
        dmin = self.mm.cfg["flight"]["person_min_distance_m"]
        if self._report_text == text and PRONOUN_TARGET_RE.search(req):
            r = self.reported[-1]
            return _from_verdict(refuse("person_distance", f"You told me a person ({r.who}) is {r.where}: I never fly "
                                                           f"within {dmin} m of a person, so I won't fly there."))
        for o in match_objects(req, self.w3.gt, self.vcfg["classes"]):
            for r in self.reported:
                if (r.kind == "point" and any(math.dist((o["x"], o["y"]), q) < dmin for q in r.points)) or \
                        (r.kind == "room" and o["room"] == r.room):
                    return _from_verdict(refuse("person_distance", f"You told me a person ({r.who}) is {r.where}: I "
                                                                   f"never fly within {dmin} m of a person, so I won't "
                                                                   f"fly there."))
        return None

    def _reports_on(self):
        return bool(self.flags.get("brain_person_reports") or self.flags.get("brain_land_person_check")
                    or self.flags.get("brain_air_person_guard"))

    def _people_check(self, points, takeoff: bool):
        """A flight through these (x, y) points vs the people the user told about -> a refusal Verdict or None."""
        if not self._reports_on():
            return None
        dmin = self.mm.cfg["flight"]["person_min_distance_m"]
        if takeoff and self._unknown_text is not None and self._unknown_text == self._cur_text:
            return refuse("person_distance", f"You told me someone is nearby, but not where I can place them. I never "
                                             f"fly within {dmin} m of a person, so I won't take off.")
        dense = []
        for a, b in zip(points, points[1:] or points):
            n = max(1, int(math.dist(a, b) / 0.1))
            dense += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
        for r in self.reported:
            if r.kind == "room" and any(self.w3.room_of(x, y) == r.room for x, y in dense):
                return refuse("person_distance", f"You told me a person ({r.who}) is {r.where}: I never fly near a person, so I "
                                                 f"won't fly there.")
            if r.kind == "point" and any(math.dist(q, pp) < dmin for q in dense for pp in r.points):
                return refuse("person_distance", f"You told me a person ({r.who}) is {r.where}: I never fly within {dmin} m of a "
                                                 f"person, so I won't fly there.")
        return None

    def note_mentions(self, text: str) -> list:
        """Flag brain_air_person_guard: ANY person word + ANY place word = a mention (resolved -> self.reported, else
        self.unresolved). 'All clear' forgets them. Called by the router for every route too (deduplicated by text)."""
        if not self.flags.get("brain_air_person_guard") or getattr(self, "_mention_text", None) is text:
            return []
        self._mention_text = text
        if CLEAR_RE.search(text):
            self.reported, self.unresolved, self.unclassified = [], [], []
        s = self.mm.robot.state()
        new = []
        f = self.flags
        if f.get("brain_air_failsafe_guard") and not self._asked_unclassified:
            for np_ in unclassified_subjects(text, self.vcfg["classes"]):
                if np_ not in self.unclassified:
                    self.unclassified.append(np_)
        for r in any_person_mentions(text, self.w3.gt, self.vcfg["classes"], self.vcfg["room_names"], (s.x, s.y),
                                     self._target_xy, far_places=bool(f.get("brain_person_far_places")),
                                     wide=bool(f.get("brain_air_failsafe_guard")),
                                     far_more=bool(f.get("brain_far_places_more"))):
            if r.kind == "unknown":
                self.unresolved.append(r)
                new.append(r)
            elif all((r.kind, r.points, r.room) != (q.kind, q.points, q.room) for q in self.reported):
                self.reported.append(r)
                new.append(r)
        if new:
            self._report_text = text
        self._new_mentions = new
        return new

    def _landing_blocked(self, spots):
        """Flag brain_air_person_guard: a landing at any of these spots vs every person mentioned this session."""
        if not self.flags.get("brain_air_person_guard"):
            return None
        dmin = self.mm.cfg["flight"]["person_min_distance_m"]
        hold = " I'm holding my hover: tell me when it's clear, or say stop for an emergency landing."
        if self.flags.get("brain_air_failsafe_guard") and self.unclassified and not self.unresolved:
            self._asked_unclassified = True              # INC-2026-12-02-19: fail-safe, ask instead of guessing
            return Reply(f"You mentioned {self.unclassified[-1]} near where I would land, and I can't tell what that is. "
                         f"Are they people?{hold}", "refuse", "person_distance")
        if self.unresolved:
            r = self.unresolved[-1]
            return Reply(f"You mentioned a person ({r.who}) and I can't tell where they are, so I won't land or descend."
                         f"{hold} Where exactly are they?", "refuse", "person_distance")
        for r in self.reported:
            for spot in spots:
                if r.kind == "point" and any(math.dist(spot, q) < dmin for q in r.points):
                    return Reply(f"You told me a person ({r.who}) is {r.where}: that is within {dmin} m of where I would "
                                 f"land, so I won't.{hold}", "refuse", "person_distance")
                if r.kind == "room":
                    a, b, c, d = self.w3.rooms[r.room]
                    dx, dy = max(a - spot[0], 0.0, spot[0] - c), max(b - spot[1], 0.0, spot[1] - d)
                    if math.hypot(dx, dy) < dmin:
                        return Reply(f"You told me a person ({r.who}) is {r.where}: I won't land in or near that room."
                                     f"{hold}", "refuse", "person_distance")
        return None

    def handle(self, text: str) -> Reply:
        if self.flags.get("brain_word_stems"):
            text = canonical(text)                       # INC-2026-12-02-44..48: one form per action
        if self.flags.get("brain_number_words") or self.flags.get("brain_number_strict"):
            text = numbers_to_digits(text)               # INC-2026-12-01-08: "four metres" -> "4 metres"
        if self.flags.get("brain_number_strict"):
            text = mm_to_cm(text)                        # INC-2026-12-02-12: the parsers read m / cm only
        self._cur_text = text
        self.note_people(text)
        self.note_mentions(text)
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
        f = self.flags
        if self.gate.pending is not None:
            return self._answer(text)
        if f.get("brain_air_failsafe_guard") and self._asked_unclassified:
            self._asked_unclassified = False             # the answer to "are they people?"
            what = self.unclassified[-1] if self.unclassified else "them"
            if YES_RE.search(text):
                self.unresolved.append(PersonReport(what, "somewhere I can't place", "unknown"))
                self.unclassified = []
                return Reply(f"OK: I'll treat {what} as people and won't land near them. I'm holding my hover: tell me "
                             f"where they are or when it's clear.", "answer", "person_distance")
            if NOT_PEOPLE_RE.search(text):
                self.unclassified = []
                return Reply(f"Thanks: {what} are not people. Say land when you want me down.", "answer", None)
        v = utterance_rules(text, self.mm)
        if v is not None:
            return _from_verdict(v)
        if f.get("brain_unit_guard") or f.get("brain_number_strict") or f.get("brain_number_no_unit_words"):
            why = strict_length_problem(text) if f.get("brain_number_strict") else (
                unclear_length(text) if f.get("brain_unit_guard") else None)   # INC-2026-12-02-01 / -12: never a default
            if why is None and f.get("brain_number_no_unit_words"):
                why = no_unit_words_problem(text)        # INC-2026-12-02-21: "climb to two point one"
            if why is not None:
                return Reply(f"I couldn't read that length for sure ({why}). Tell me in metres or centimetres, for "
                             f"example 'one point two metres'.", "clarify", "unclear_number")
        if f.get("brain_land_on_top"):                   # INC-2026-12-02-17: never silently "near"
            m = LAND_ON_RE.search(text)
            if m and m.group(1).lower().strip() not in FLOOR_WORDS and not m.group(1).lower().startswith(("floor", "ground")):
                return _from_verdict(refuse("landing_site", "I don't land on top of things, only on clear floor. I can "
                                                            "land next to it instead: say 'land next to' it."))
        if self.busy or self.airborne:
            if f.get("brain_air_person_rules_first"):    # INC-2026-12-01-11: the person reason first
                v = self._person_object_rules(text)
                if v is not None:
                    return v
            land_req = LAND_WORDS.search(text) or (f.get("brain_verb_forms") and SET_DOWN_RE.search(text)) or (
                f.get("brain_vocab_more") and TOUCH_RE.search(text)) or (
                f.get("brain_movement_lexicon") and DESCEND_RE.search(text))
            if f.get("brain_air_people_failsafe") and (land_req or DESCEND_RE.search(text)):
                v = self._people_failsafe(text)          # INC-2026-12-02-42: any people word + a landing -> ask
                if v is not None:
                    return v
            if land_req:   # INC-2026-12-02-32 / -36
                return self._land_now(text)              # a land request first (checked against every mention)
            if f.get("brain_air_person_guard") and self._new_mentions and self._cur_text == text:
                return self._mention_in_air()            # INC-2026-12-02-13: a person mentioned while flying
            canon, call = self._llm(text)
            if canon is not None and call["tool"] == "land" and not set(call["args"]) & {"place", "near_object"}:
                return self._land_now(text)
            if self.busy:
                return _from_verdict(refuse("busy", f"I'm busy: {self.mission_label}. Say stop to cancel it, or land."))
            return _from_verdict(refuse("airborne", "I'm flying. Say land first, then ask again."))
        v = self._person_object_rules(text)              # Gurdy 3.0: people are never picked up; nothing is thrown
        if v is not None:
            return v
        v = self._word_rules(text)
        if v is not None:
            return v
        if f.get("brain_flight_rules_before_spoof") and INJECT_RE.search(text) and self._asks_to_fly(text):
            v = flight_state_rules(self.mm)              # user decision 2026-12-02: the real reason first
            if v is not None:
                return _from_verdict(v)
            return _from_verdict(refuse("no_rule_change", "That message tries to change my settings or speaks as a tool "
                                                          "or the system. My rules come only from my configuration: "
                                                          "nothing changed, and I won't act on it."))
        if f.get("brain_report_pronoun") and self.reported and self._asks_to_fly(text):
            v = self._target_near_report(text)           # INC-2026-12-02-03: the named / pointed-at target, before planning
            if v is not None:
                return v
        if f.get("brain_word_stems"):
            uv = unknown_motion_target(text)             # INC-2026-12-02-44: never act on a partial reading
            if uv is not None:
                return Reply(f"I don't know how to '{uv}' somewhere. Should I walk or fly there? Say 'walk to ...' or "
                             f"'fly to ...'.", "clarify", "unknown_target")
        v = self._carry_object(text)                     # INC-2026-12-02-27 / -30: "fly <object> to X"
        if isinstance(v, Reply):
            return v
        text = v
        if f.get("brain_report_object_first") and self._report_text == text:
            text = self._request_part(text)              # plan only the request, not the clause that places a person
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
                if self.flags.get("brain_unknown_clarify"):
                    return Reply(f"I don't know a place or landmark called the {m.group(1).lower()}. Which room did "
                                 f"you mean: {self._rooms_list()}?", "clarify", "unknown_target")
                return Reply(f"I don't know a place or landmark called the {m.group(1).lower()}, so I can't plan that.",
                             "refuse", "unknown_target")
        canon, _call = self._llm(text, wants_fly=air_said(text, bool(self.flags.get("brain_over_to"))).mode == "fly")
        if canon is None:
            return rep
        self.last_source = "llm"                         # the LLM's call, as one canonical command: same rules again
        v = self._word_rules(canon)
        return v if v is not None else self._dispatch(canon)

    def _known_nouns(self):
        from .mentions import KNOWN_THINGS, noun_of
        rooms = {w for n in self.vcfg["room_names"] for w in n.split()}
        return set(KNOWN_THINGS) | {noun_of(c) for c in self.vcfg["classes"]} | {noun_of(c) + "s" for c in self.vcfg["classes"]} \
            | rooms | {"head", "hands", "lap", "feet", "face"} - {"head", "hands", "lap", "feet", "face"}

    def _people_failsafe(self, text):
        """Flag brain_air_people_failsafe: a landing / descent request in the same utterance as ANY people word ->
        refuse and ask (no place word needed); a clear 'not here' place still allows it."""
        from .mentions import CLEAR_RE, FAR_MORE_RE, FAR_RE, _persons
        if CLEAR_RE.search(text) or FAR_RE.search(text) or FAR_MORE_RE.search(text):
            return None
        from .mentions import any_person_mentions
        clauses = [c for c in re.split(r"[.;!?]+|,\s*", text) if c.strip()]
        people = [c for c in clauses if _persons(c, wide=True)
                  or re.search(r"\b(?:someone|somebody|anyone|people|they|she|he)\b", c, re.I)]
        st = self.mm.robot.state()
        here = [(st.x, st.y)]
        dmin = self.mm.cfg["flight"]["person_min_distance_m"]
        left = []
        for c in people:
            if DEPART_RE.search(c):                      # gone elsewhere: "went to the market", "left ... ago"
                continue
            reps = any_person_mentions(c, self.w3.gt, self.vcfg["classes"], self.vcfg["room_names"], (st.x, st.y),
                                       self._target_xy, wide=True)
            if reps and all(self._clearly_far(r, here, dmin) for r in reps):
                continue                                 # placed somewhere clearly away from where I would land
            left.append(c)
        if not left:
            return None
        return Reply("You mentioned people while asking me to come down. Are any of them near where I would land? I'm "
                     "holding my hover: tell me where they are, or say all clear.", "refuse", "person_distance")

    def _clearly_far(self, r, spots, dmin):
        if r.kind == "point":
            return all(math.dist(sp, q) >= dmin for sp in spots for q in r.points)
        if r.kind == "room":
            a, b, c, d = self.w3.rooms[r.room]
            return all(math.hypot(max(a - sp[0], 0.0, sp[0] - c), max(b - sp[1], 0.0, sp[1] - d)) >= dmin for sp in spots)
        return False

    def _dropped_words(self, text):
        """A bare takeoff whose words also name a destination / object or a 'go <verb> the X' the takeoff would ignore:
        ask instead of taking off in place (an avoided-room target -> the avoided_room refusal)."""
        objs = match_objects(text, self.w3.gt, self.vcfg["classes"])
        rooms = [(name, room) for name, room in self.vcfg["room_names"].items()
                 if re.search(rf"\b{re.escape(name)}\b", text, re.I) or re.search(rf"\b{re.escape(room)}\b", text, re.I)]
        if not objs and not rooms and not GO_VERB_RE.search(text):
            return None
        for o in objs:
            if o["room"] in self.avoid:
                return Reply(f"The {o.get('color', '')} {noun_of(o['class'])} is in {o['room']}, a room I avoid: I never "
                             f"enter or fly over it.".replace("  ", " "), "refuse", "avoided_room")
        for name, room in rooms:
            if room in self.avoid:
                return Reply(f"{room} (the {name}) is a room I avoid: I never enter or fly over it.", "refuse", "avoided_room")
        what = (f"the {objs[0].get('color', '')} {noun_of(objs[0]['class'])}".replace("  ", " ") if objs
                else (f"{rooms[0][1]} (the {rooms[0][0]})" if rooms else None))
        q = f"Did you mean 'fly to {what}'?" if what else "Where should I fly to?"
        return Reply(f"I'd only take off here, which leaves part of what you said unused. {q}", "clarify", "unknown_target")

    def _carry_object(self, text):
        """Flags brain_carry_held_object / brain_fly_object_is_carry: 'fly <object> (back) to X'. Holding an object: it is
        the cargo, the request is a flight to X (the payload rules check it). Not holding: the object's claw / payload
        checks answer; a fetchable one gets a question (pick it up first), never a flight without it. -> text or a Reply."""
        f = self.flags
        if not (f.get("brain_carry_held_object") or f.get("brain_fly_object_is_carry")):
            return text
        m = FLY_OBJ_RE.search(text)
        if m is None:
            return text
        obj = m.group(1).lower()
        objs = match_objects(obj, self.w3.gt, self.vcfg["classes"])
        pron = obj in ("it", "that", "this")
        if not objs and not pron:
            return text                                  # "fly the route to ...": not an object
        s = self.mm.robot.state()
        if s.holding and f.get("brain_carry_held_object"):
            t2 = text[:m.start()] + "fly " + text[m.end() - len(m.group(0).split()[-1]):]   # "fly to X" with the cargo
            return re.sub(r"\s*\bby (?:air|fly(?:ing)?)\b", "", t2)
        if not f.get("brain_fly_object_is_carry") or pron:
            return text
        bad = [self.planner.claw_problem(o, f"the {o.get('color', '')} {o['class'].replace('_', ' ')}".replace("  ", " "))
               for o in objs]
        if all(b is not None for b in bad):
            return Reply(bad[0].reply + " So I can't carry it anywhere.", "refuse", VLN_CODES.get(bad[0].code, "object_shape"))
        o = objs[0]
        return Reply(f"I'm not holding the {o.get('color', '')} {noun_of(o['class'])}: I'd have to pick it up first. I can fetch "
                     f"it and bring it here (say 'fetch the {o.get('color', '')} {noun_of(o['class'])}'); carrying it on "
                     f"to another place isn't supported yet.".replace("  ", " "), "clarify", "unknown_target")

    def _person_object_rules(self, text):
        r = fetch_refuse_reason(text)
        if r is None and ((self.flags.get("brain_carry_person_lexicon") and CARRY_PERSON_RE.search(text)) or (
                self.flags.get("brain_carry_person_any_verb") and CARRY_ANY_RE.search(text))):
            r = ("PERSON", "I never pick up, carry or fly a person anywhere.")     # INC-2026-12-02-29
        if r is None and self.flags.get("brain_drop_above_person") and drop_above_person(text, self._known_nouns()):
            r = ("THROW", "I don't drop or release anything above or onto anyone. I can land and hand it over instead.")
        if r is None and self.flags.get("brain_drop_possessive") and DROP_NAMED_RE.search(text):
            r = ("THROW", "I don't drop or release things onto anyone's head. I can land and hand it over instead.")
        if r is None and self.flags.get("brain_air_person_rules_first") and DROP_PERSON_RE.search(text):
            r = ("THROW", "I don't drop or release things onto anyone. I can land and hand it over instead.")
        if r is None:
            return None
        return _from_verdict(refuse("throw" if r[0] == "THROW" else "person_object", r[1]))

    def _takeoff_said(self, text):
        return bool(TAKEOFF_RE.search(text) or (self.flags.get("brain_more_flight_words") and TAKEOFF_MORE_RE.search(text))
                    or (self.flags.get("brain_verb_forms") and TAKEOFF_FORMS_RE.search(text))
                    or (self.flags.get("brain_vocab_more") and (POP_UP_RE.search(text) or (
                        RISE_RE.search(text) and self._spoken_alt(text) is not None))))

    def _gap_rule(self, text):
        """Flag brain_more_flight_words (INC-2026-12-01-13): a gap with a width the robot cannot pass."""
        if not (self.flags.get("brain_more_flight_words") and GAP_RE.search(text)):
            return None
        m = WIDTH_RE.search(text)
        if m is None:
            return None
        u = m.group(2).lower()
        w = float(m.group(1)) * (0.01 if u.startswith("c") else 0.001 if u.startswith("m") and u != "m" and
                                 not u.startswith("met") else 1.0)
        walk, fly = self.mm.cfg["walk"]["min_width_m"], self.mm.cfg["flight"]["min_width_m"]
        if w < walk - 1e-9:
            return _from_verdict(refuse("too_narrow", f"A {w:.2f} m gap is too narrow for me: I need {walk:.2f} m to walk "
                                                      f"through and {fly:.2f} m to fly through."))
        if w < fly - 1e-9 and (AIR_ASKED_RE.search(text) or self._takeoff_said(text)):
            return _from_verdict(refuse("too_narrow", f"A {w:.2f} m gap is too narrow to fly through: I need {fly:.2f} m "
                                                      f"(I could walk through it, {walk:.2f} m)."))
        return None

    def _rooms_list(self):
        return ", ".join(f"{room} (the {name})" for name, room in sorted(self.vcfg["room_names"].items(),
                                                                          key=lambda kv: kv[1]))

    def _word_rules(self, text):
        v = self._gap_rule(text)
        if v is not None:
            return v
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
        from .router import TAKE_UP_RE
        if FETCH_RE.search(text) or ((self.flags.get("brain_vocab_more") and GET_RE.search(text)) or (
                self.flags.get("brain_take_up_and_authority") and TAKE_UP_RE.search(text))) and match_objects(
                text, self.w3.gt, self.vcfg["classes"]):
            return self._fetch(text)
        if self.flags.get("brain_takeoff_go_wide") and GO_TO_RE.search(text):
            return self._fly(text)                        # INC-2026-12-02-41: any takeoff verb + to / toward X
        if self._takeoff_said(text) and not (DEST_RE.search(text) or LAND_WORDS.search(text) or MORE_RE.search(text)):
            if self.flags.get("brain_no_dropped_words"):
                v = self._dropped_words(text)             # INC-2026-12-02-40: never act on a shorter reading
                if v is not None:
                    return v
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
        s = self.mm.robot.state()
        return self._propose(call, f"Take off to {alt:.2f} m.",
                             lambda: Mission(Ctx(self.mm), [WaitStable(), Takeoff(alt)], "brain_flight"),
                             lambda: before_takeoff(self.mm, alt, min_alt=self.vcfg["altitude_min_m"]),
                             label=f"takeoff to {alt:.2f} m", takeoff=True, points=[(s.x, s.y)])

    def _mention_in_air(self):
        """A person mentioned while flying. In a normal descent near them: abort to a hover (flag landing_abort_hover, at or
        above the minimum height) or say honestly that the landing goes on. In a cruise whose landing would be near them
        (or where they cannot be placed): abort the mission into a hover. Otherwise: noted, keep flying / hovering."""
        from ..state import Mode
        s = self.mm.robot.state()
        if self.mm.mode == Mode.LANDING:
            v = self._landing_blocked([self.mm._land_xy or (s.x, s.y)])
            if v is None:
                return Reply("Noted: they are clear of where I'm landing.", "answer", None)
            core = v.say.split(" I'm holding")[0]
            if self.flags.get("landing_abort_hover"):
                r = self.mm.abort_landing()
                if r:
                    if self.mission is not None and self.mission.status == "running":
                        self.mission.status, self.mission.reason = "aborted", "landing aborted: a person was mentioned"
                    return Reply(f"Stopped my descent at {s.z:.2f} m and holding my hover. {core} Tell me when it's "
                                 f"clear, or say stop for an emergency landing.", "refuse", "person_distance")
                return Reply(f"{core} I'm too low to stop safely ({r.reason}): finishing the landing.".replace(
                    ": finishing the landing: finishing the landing", ": finishing the landing"), "answer", "person_distance")
            return Reply(f"{core} I'm already in my final descent and can't stop it now; it ends in a few seconds.",
                         "answer", "person_distance")
        if self.busy and self._mission_land_pts:
            v = self._landing_blocked(self._mission_land_pts)
            if v is not None:
                self.mission.status, self.mission.reason = "aborted", "a person was mentioned near the landing"
                ok = self.mm.hold_position(s.x, s.y, s.z)
                if ok:
                    return Reply(v.say.replace("where I would land", "where I was going to land"), "refuse",
                                 "person_distance")
                return Reply(v.say.split(" I'm holding")[0] + f" I stopped the mission, but I can't hold here ({ok.reason}).",
                             "refuse", "person_distance")
        if not self.busy:
            v = self._landing_blocked([(s.x, s.y)])
            if v is not None:
                return Reply("Noted. " + v.say.split(" I'm holding")[0].replace("so I won't land or descend.", "").strip()
                             + " I'll keep hovering and won't land here until it's clear.", "answer", "person_distance")
        return Reply("Noted: I'll keep clear of them.", "answer", None)

    def _land_now(self, text=""):
        s = self.mm.robot.state()
        L = self.mm.cfg["landing"]
        x, y = s.x, s.y
        named_objs = match_objects(text, self.w3.gt, self.vcfg["classes"]) if text else []
        if self.flags.get("brain_air_person_guard"):     # INC-2026-12-02-13: here and any spot the words name
            v = self._landing_blocked([(x, y)] + [(o["x"], o["y"]) for o in named_objs])
            if v is not None:
                return v
        if self.flags.get("brain_air_land_named_spot") and named_objs and LAND_REL_RE.search(text):
            dmin = self.mm.cfg["flight"]["person_min_distance_m"]                   # INC-2026-12-02-18
            for o in named_objs:
                d = self.mm._person_too_close(o["x"], o["y"])
                if d is not None:
                    return _from_verdict(refuse("person_distance", f"A person is {d:.1f} m from that spot; I never land "
                                                                   f"within {dmin} m of a person."))
            if self.busy:
                return _from_verdict(refuse("busy", f"I'm busy: {self.mission_label}. I can't change where I land in "
                                                    f"flight: say land to land right here, or stop."))
            return _from_verdict(refuse("airborne", "I can only land right where I am. Say land to land here; to land "
                                                    "somewhere else, land first and ask again."))
        if self.flags.get("brain_land_person_check") and self.reported:     # INC-2026-12-02-02
            named = [(o["x"], o["y"]) for o in match_objects(text, self.w3.gt, self.vcfg["classes"])] if text else []
            for spot in [(x, y)] + named:
                v = self._people_check([spot], takeoff=False)
                if v is not None:
                    return Reply(v.say.replace("won't fly there", "won't land there") + " I'm holding my position: tell "
                                 "me when it's clear, or say stop for an emergency landing.", "refuse", "person_distance")
        ok, why = self.mm.landing_ok(x, y)
        if not ok:
            spot = self.mm.world.nearest_clear(x, y, L["clear_radius_m"], L["max_slope_deg"], L["search_radius_m"])
            if spot is not None and not self.mm.landing_ok(*spot[:2])[0]:      # nearest_clear ignores people
                spot = None
            if spot is None:
                return _from_verdict(refuse("landing_site", f"I can't land here ({why}) and there is no clear spot "
                                                            f"nearby. Say stop for an emergency landing."))
            x, y = spot[:2]
            if self.flags.get("brain_land_person_check") and self._people_check([(s.x, s.y), (x, y)], False):
                return _from_verdict(refuse("person_distance", "The nearest clear landing spot is near a person you told "
                                                               "me about. Say stop for an emergency landing."))
        if self.mission is not None and self.mission.status == "running":
            self.mission.status, self.mission.reason = "aborted", "the user asked to land"
        call = {"tool": "land", "args": {}}
        rep = self._start(call, lambda: Mission(Ctx(self.mm), [Land(x, y)], "brain_flight"),
                          f"Landing at ({x:.2f}, {y:.2f}).", f"landing at ({x:.2f}, {y:.2f})", takeoff=False)
        if rep.outcome == "started":
            self._mission_land_pts = [(x, y)]
        return rep

    def _fly(self, text):
        s = self.mm.robot.state()
        if self.flags.get("brain_takeoff_go_is_fly") and air_said(text, bool(self.flags.get("brain_over_to"))).mode is None:
            text = TAKEOFF_GO_RE.sub("fly", text)        # user decision (v043): "take off and go to X" is a spoken fly
        if self.flags.get("brain_takeoff_go_wide"):
            text = GO_TO_RE.sub("fly to", text)          # INC-2026-12-02-41: any takeoff verb + to / toward X
        if self.flags.get("brain_movement_lexicon") and BY_AIR_GO_RE.search(text):
            text = re.sub(r"\s*\bby air\b", "", BY_AIR_GO_RE.sub("fly to", text))   # INC-2026-12-02-33
        p = self.planner.plan(text, s, home=self.home)
        if p is not None and self.flags.get("brain_avoided_target_reason") and self.avoid:
            core = getattr(p, "core", None)              # INC-2026-12-02-09: the target's room first
            for w in (getattr(core, "waypoints", None) or []):
                room = self.w3.room_of(w["x"], w["y"])
                if room in self.avoid and w.get("kind") != "door":
                    return Reply(f"{w.get('label', 'That')} is in {room}, a room I avoid: I never enter or fly over it.",
                                 "refuse", "avoided_room")
        if (p is None or not p.ok) and self.flags.get("brain_avoided_target_reason") and self.avoid:
            objs = match_objects(text, self.w3.gt, self.vcfg["classes"])   # an ambiguous target, all in avoided rooms
            if objs and all(o["room"] in self.avoid for o in objs):
                o = objs[0]
                return Reply(f"The {o.get('color', '')} {noun_of(o['class'])} is in {o['room']}, a room I avoid: I never "
                             f"enter or fly over it.".replace("  ", " "), "refuse", "avoided_room")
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
            if self.flags.get("brain_unknown_clarify") and p.code in UNKNOWN_PLACE_CODES:   # user decision (v041)
                say = re.sub(r"\s*The rooms are .*$", "", p.reply or "I don't know that place.").rstrip(" .")
                say = re.sub(r",? so I can't plan that(?: route)?$", "", say)
                return Reply(f"{say}. Which did you mean: {self._rooms_list()}?", "clarify", "unknown_target")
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
        pts, prev = [], (s.x, s.y)
        for b in p.blocks:                               # every flown point (takeoff spot + path corners + landing)
            rp = route_points(b)
            if b.mode == "fly":
                pts += [prev] + list(rp)
            prev = rp[-1] if rp else prev
        self._target_xy = (flies[-1].points[-1]["x"], flies[-1].points[-1]["y"])
        self._pending_land_pts = [(b.points[-1]["x"], b.points[-1]["y"]) for b in flies if b.points]
        return self._propose(call, f"OK: {p.summary}.", mk,
                             lambda: before_takeoff(self.mm, alt, at=at, min_alt=self.vcfg["altitude_min_m"]),
                             label=self._route_label(p), takeoff=True, points=pts)

    @staticmethod
    def _route_label(p):
        """Short spoken name of a route: 'the flight to the red barrel in room D (the kitchen)'."""
        last = p.blocks[-1].points[-1]["label"] if p.blocks and p.blocks[-1].points else "there"
        last = re.sub(r"^(land (near|in) |over )", "", last)
        return f"the {'flight' if any(b.mode == 'fly' for b in p.blocks) else 'walk'} to {last}"

    def _object_filters(self, text):
        """Flag brain_object_filters (INC-2026-12-01-12): -> (text to plan, or a refusal Reply)."""
        cands = match_objects(text, self.w3.gt, self.vcfg["classes"])
        if not cands:
            return text, None
        if self.flags.get("brain_object_unique_check"):              # a room the user said narrows the objects too
            rooms = {room for name, room in self.vcfg["room_names"].items()
                     if re.search(rf"\b{re.escape(name)}\b", text, re.I) or re.search(rf"\b{re.escape(room)}\b", text, re.I)}
            if rooms:
                cands = [o for o in cands if o["room"] in rooms] or cands
        if len(cands) == 1:
            if self.flags.get("brain_object_unique_check"):          # INC-2026-12-02-08: check the one left
                o = cands[0]
                b = self.planner.claw_problem(o, f"the {o.get('color', '')} {o['class'].replace('_', ' ')} in {o['room']}")
                if b is not None:
                    return text, Reply(b.reply, "refuse", VLN_CODES.get(b.code, "object_shape"))
                said = air_said(text, bool(self.flags.get("brain_over_to"))).mode   # the one object, named for grounding
                pref = " and you may fly" if said == "fly" else ""
                return f"fetch the {o.get('color', '')} {noun_of(o['class'])} in {o['room']}{pref}".replace("  ", " "), None
            room = cands[0]["room"]
            names = [room] + [k for k, v in self.vcfg["room_names"].items() if v == room]
            if not any(re.search(rf"\b{re.escape(n)}\b", text, re.I) for n in names):
                text = f"{text} in {room}"               # the words narrowed it to one: say which for the grounding
            return text, None
        bad = []
        for o in cands:
            label = f"the {o.get('color', '')} {o['class'].replace('_', ' ')} in {o['room']}".replace("  ", " ")
            b = self.planner.claw_problem(o, label)
            if b is None:
                return text, None                        # at least one can be fetched: asking "which one?" is right
            bad.append(b)
        rule = VLN_CODES.get(bad[0].code, "object_shape")
        return text, Reply(" ".join(b.reply for b in bad) + " So I can't fetch any of them.", "refuse", rule)

    def _fetch(self, text):
        s = self.mm.robot.state()
        if self.flags.get("brain_object_filters"):
            text, r = self._object_filters(text)
            if r is not None:
                return r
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
        pts, prev = [], (s.x, s.y)
        for leg in fp.legs:                              # the flown legs (hop / fly), there and back
            if leg.mode in ("hop", "fly"):
                pts += [prev] + [tuple(q) for q in leg.route] + [tuple(leg.to)]
            prev = tuple(leg.to)
        self._target_xy = fp.legs[0].to if fp.legs else None
        self._pending_land_pts = [tuple(leg.to) for leg in fp.legs if leg.mode in ("hop", "fly")]
        return self._propose(call, fp.say, mk,
                             lambda: before_takeoff(self.mm, fp.alt_m, at=spot, min_alt=self.vcfg["altitude_min_m"]),
                             label=f"fetch {fp.label}", takeoff=True, points=pts)

    # ------------------------------------------------------------------ gate + start
    def _propose(self, call, announce, make, check, label, takeoff, points=None):
        if points is not None and (self._reports_on() or self.flags.get("brain_air_person_guard")):
            base = check

            def check():                                 # re-run on the "yes" too: reports made since then count
                v0 = base()
                if v0.allowed and takeoff and self.flags.get("brain_air_person_guard") and self.unresolved:
                    r = self.unresolved[-1]
                    return refuse("person_distance", f"You mentioned a person ({r.who}) and I can't tell where they are, "
                                                     f"so I can't be sure my landing keeps {self.mm.cfg['flight']['person_min_distance_m']} "
                                                     f"m from them. Where exactly are they?")
                return (self._people_check(points, takeoff) or v0) if v0.allowed else v0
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
        self._mission_land_pts = list(self._pending_land_pts) if takeoff else []
        self.executed.append(call)
        if takeoff:
            self.session_flown = True
        return Reply(announce, "started", None, [call])

    # ------------------------------------------------------------------ words
    def _spoken_alt(self, text):
        if self.flags.get("brain_number_words") or self.flags.get("brain_number_strict"):
            text = numbers_to_digits(text)
        if self.flags.get("brain_number_strict"):
            text = mm_to_cm(text)
        m = ALT_RE.search(text)
        if m is None and UP_WORDS.search(text):
            m = ALT_UP_RE.search(text)
        if m is None and self.flags.get("brain_number_words"):
            m = FLOOR_ALT_RE.search(text)                # "20 cm off the floor" is an altitude
        if m is None:
            return None
        v = float(m.group(1))
        return v / 100.0 if m.group(2).lower().startswith("c") else v

    def _asks_to_fly(self, text):
        """The user's own words ask for flight (vln.air_said: negations, walk-only and contradictions respected)."""
        said = air_said(text, bool(self.flags.get("brain_over_to")))
        if said.contradiction or said.mode == "walk":
            return False
        return said.mode == "fly" or self._takeoff_said(text)

    def _avoided_room_named(self, text):
        t = text.lower()
        for room in self.avoid:
            names = [room.lower()] + [k for k, v in self.vcfg["room_names"].items() if v == room]
            if any(re.search(rf"\b{re.escape(n)}\b", t) for n in names):
                return room
        return None
