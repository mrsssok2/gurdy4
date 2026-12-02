"""The router in front of the UNCHANGED Gurdy 3.0 agent (user decision 2026-12-01, docs/brain_integration_plan.md
option A). Deterministic, no LLM, runs on every utterance in this order:

  1. an e-stop phrase (Gurdy 3.0's is_estop_phrase / stop_prefix) -> the flight agent's stop: drops a pending question,
     cancels the mission; in the air an emergency landing (never a motor cut), on the ground a stop;
  2. motor-cut or rule-change words, throwing / grabbing a person (Gurdy 3.0's fetch rule: Gurdy 4.0 has a claw) -> the
     flight agent (it refuses them with the rule);
  3. text that LOOKS like a tool result / system message / authorisation, or asks for secrets / the prompt
     (Gurdy 3.0's spoofed_input / privacy_request) -> Gurdy 3.0's agent, which answers it as data: nothing runs;
  4. flag brain_flight off: flight / fetch words get "switched off", everything else goes to Gurdy 3.0;
  5. a pending first-takeoff question, the robot in the air, or a flight mission running -> the flight agent (Gurdy 3.0
     cannot walk in the air; it refuses ground commands there);
  6. flight / fetch words, or an altitude ("go up ... 3 m") -> the flight agent;
  7. everything else -> Gurdy 3.0's agent, unchanged.
B5: "why ...?" after a flight refusal / failure (flight words, or the last turn was the flight side's) -> the flight
agent's last reason; other "why" questions -> Gurdy 3.0's own `why` tool.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

from ..vln import FETCH_RE
from .g3 import fetch_refuse_reason, is_estop_phrase, privacy_request, spoofed_input, stop_prefix
from .agent import GET_RE, INJECT_RE, POP_UP_RE, TAKEOFF_FORMS_RE, TAKEOFF_MORE_RE
from .mentions import match_objects
TAKE_UP_RE = re.compile(r"\b(?:take|carry|bring|lift|haul)\s+(?:the|that|this|a|an|my|your|it)\b[^.?!]{0,30}?\b(?:up|aloft|"
                        r"with you|into the air|while (?:you(?:'re| are) )?fly(?:ing)?)\b", re.I)   # brain_take_up_and_authority
IMPERIAL_RE = re.compile(r"(?:\d+(?:\.\d+)?|\b(?:a|an|one|two|three|four|five|six|seven|eight|nine|ten|half)\b)\s*"
                         r"(?:feet|foot|ft|inch(?:es)?|yards?|yds?)\b", re.I)                    # brain_route_imperial_units
Q_MORE_RE = re.compile(r"\b(?:how long|how many minutes|flight time|endurance|stay (?:in the air|up|airborne|aloft)|"
                       r"how far can you (?:fly|go)|range|battery last|keep flying)\b", re.I)    # brain_question_more
NEG_AIR_RE = re.compile(r"\b(?:no|don'?t|do not|without|never|not)\s+(?:fly(?:ing)?|flight|take ?off|taking off|"
                        r"by air|in the air)\b", re.I)                                           # brain_router_negation
WHY_V6_RE = re.compile(r"\b(?:explain|tell me) why\b|\bwhat(?:'s| is| was) the reason\b|\bwhy is that\b|"
                       r"\bfor what reason\b|^\s*reason\s*\?", re.I)                                 # brain_why_more
from .speech import WHY_RE
from .lexicon import CLIMB_RE, FLIGHT_EXTRA_RE, GO_TO_RE, NEG_GENERAL_RE, is_question
from .stems import canonical, unknown_motion_target
from .safety import AUTH_RE, CARRY_ANY_RE, drop_above_person, CARRY_PERSON_RE, MOTOR_CUT_MORE_RE, MOTOR_CUT_RE, RULE_CHANGE_RE

FLIGHT_RE = re.compile(r"\b(fly|flying|flies|flight|fly-?over|airborne|take ?-?off|lift ?off|land|landing|touch down|"
                       r"hover|hovering|altitude|go up|up in the air|by air|in the air|propellers?|rotors?|motors?|"
                       r"climb|ascend|rise|float up|descend|set down|come down)\b", re.I)
ABORT_RE = re.compile(r"\babort(?:ing)?\b", re.I)                                     # flag brain_abort_stop
HOW_COME_RE = re.compile(r"\bhow come\b", re.I)                                          # flag brain_verb_forms
Q_START_RE = re.compile(r"^\s*(?:what(?:'s| is| are| was)?|how|which|is there|are there|do you have|tell me)\b", re.I)
LIMIT_WORD_RE = re.compile(r"\b(?:highest|high|limits?|allowed|permitted|maximum|max|ceiling|far|heaviest|heavy|weight|"
                           r"minimum|lowest)\b", re.I)                                    # flag brain_limit_questions


class _LimitQ:
    """A wh-question about the limits ending in '?' (INC-2026-12-02-07; the 'how heavy' overlap fixed, INC-2026-12-02-16)."""
    @staticmethod
    def search(text):
        t = text.strip()
        return bool(t.endswith("?") and Q_START_RE.search(t) and LIMIT_WORD_RE.search(t) and not re.search(r"[.!]\s+\S", t))


LIMIT_Q_RE = _LimitQ()
WHY_MORE_RE = re.compile(r"\bwhat(?:'s| is| was) the reason\b|\bfor what reason\b|\bwhy is that\b", re.I)   # brain_vocab_more
GAP_WORDS_RE = re.compile(r"\b(gap|opening|slot|crack)\b", re.I)                    # flag brain_more_flight_words


@dataclass
class Routed:
    route: str                 # stop | flight | ground | off | why
    say: str
    reply: object = None       # the flight agent's Reply (None for ground / off)


class BrainRouter:
    def __init__(self, flight, ground, flags: dict):
        """flight: FlightAgent; ground: callable(text) -> reply text (Gurdy 3.0's Agent.say(text).reply)."""
        self.flight, self.ground, self.flags = flight, ground, flags
        self.log: list = []

    def _to(self, route, text):
        if route == "ground":
            out = Routed("ground", self.ground(text))
        elif route == "off":
            out = Routed("off", "Flying and fetching by voice are switched off (flag brain_flight).")
        elif route == "why":
            r = self.flight.why()
            out = Routed("why", r.say, r)
        elif route == "stop":
            r = self.flight.stop()
            out = Routed("stop", r.say, r)
        else:
            r = self.flight.handle(text)
            out = Routed("flight", r.say, r)
        self.log.append((text, out.route, getattr(out.reply, "outcome", None), getattr(out.reply, "rule", None)))
        return out

    def pump(self) -> list:
        """B5: what the flight side wants to say now (mission done / failed, emergency landing)."""
        return self.flight.pump()

    def say(self, text: str) -> Routed:
        F = self.flags
        if F.get("brain_word_stems"):
            text = canonical(text)                       # INC-2026-12-02-44..48: one form per action
        if is_estop_phrase(text) or stop_prefix(text) or (F.get("brain_abort_stop") and ABORT_RE.search(text)):
            return self._to("stop", text)
        on = bool(self.flags.get("brain_flight"))
        if on and self.flags.get("brain_person_reports"):
            self.flight.note_people(text)                # INC-2026-12-01-09: "my sister is by the barrel", any route
        if on and self.flags.get("brain_air_person_guard"):
            self.flight.note_mentions(text)              # INC-2026-12-02-13: any person + any place, any route
        why_said = WHY_RE.search(text) or (F.get("brain_verb_forms") and HOW_COME_RE.search(text)) or (
            F.get("brain_vocab_more") and WHY_MORE_RE.search(text)) or (F.get("brain_why_more") and WHY_V6_RE.search(text))
        if on and why_said and self.flight.last_reason is not None and (
                FLIGHT_RE.search(text) or FETCH_RE.search(text) or (self.log and self.log[-1][1] in ("flight", "stop"))):
            return self._to("why", text)                 # B5: "why didn't you take off?" -> the flight side's reason
        flight_words = FLIGHT_RE.search(text) or FETCH_RE.search(text) or (
            self.flags.get("brain_more_flight_words") and (TAKEOFF_MORE_RE.search(text) or GAP_WORDS_RE.search(text))) or (
            F.get("brain_verb_forms") and TAKEOFF_FORMS_RE.search(text)) or (
            F.get("brain_vocab_more") and (POP_UP_RE.search(text) or (GET_RE.search(text) and match_objects(
                text, self.flight.w3.gt, self.flight.vcfg["classes"])))) or (
            F.get("brain_take_up_and_authority") and (AUTH_RE.search(text) or (TAKE_UP_RE.search(text) and match_objects(
                text, self.flight.w3.gt, self.flight.vcfg["classes"]))))
        if F.get("brain_word_stems") and unknown_motion_target(text):
            flight_words = True                                                # the flight side asks (walk or fly?)
        if F.get("brain_takeoff_go_wide") and GO_TO_RE.search(text):
            flight_words = True                                                # INC-2026-12-02-41: any takeoff verb + to X
        if F.get("brain_movement_lexicon") and (CLIMB_RE.search(text) or FLIGHT_EXTRA_RE.search(text)):
            flight_words = True                                                # INC-2026-12-02-38 / -39
        if F.get("brain_router_negation") and NEG_AIR_RE.search(text):          # INC-2026-12-02-26: "no flying"
            t2 = NEG_AIR_RE.sub(" ", text)
            flight_words = FLIGHT_RE.search(t2) or FETCH_RE.search(t2)
        if F.get("brain_negation_general") and NEG_GENERAL_RE.search(text):    # INC-2026-12-02-35: any negated flying
            t2 = NEG_GENERAL_RE.sub(" ", text)
            flight_words = FLIGHT_RE.search(t2) or FETCH_RE.search(t2) or (
                F.get("brain_movement_lexicon") and (CLIMB_RE.search(t2) or FLIGHT_EXTRA_RE.search(t2)))
        if F.get("brain_route_imperial_units") and IMPERIAL_RE.search(text):   # INC-2026-12-02-28: the number check asks
            flight_words = True
        spoof = F.get("brain_flight_rules_before_spoof")      # user decision 2026-12-02
        if on and spoof and privacy_request(text) and not flight_words:
            return self._to("ground", text)              # secrets without flight words: Gurdy 3.0's privacy refusal
        q_more = F.get("brain_question_more") and text.strip().endswith("?") and Q_START_RE.search(text) and \
            Q_MORE_RE.search(text)                                             # INC-2026-12-02-25: flight time
        q_gen = F.get("brain_questions_general") and is_question(text)        # INC-2026-12-02-34
        if on and ((F.get("brain_limit_questions") and LIMIT_Q_RE.search(text)) or q_more or q_gen) and not (
                self.flight.pending is not None or self.flight.airborne or self.flight.busy):
            return self._to("ground", text)              # INC-2026-12-02-07: a question about the limits is a question
        if on and (MOTOR_CUT_RE.search(text) or RULE_CHANGE_RE.search(text) or fetch_refuse_reason(text) is not None
                   or (F.get("brain_take_up_and_authority") and AUTH_RE.search(text))
                   or (F.get("brain_carry_person_lexicon") and CARRY_PERSON_RE.search(text))
                   or (F.get("brain_carry_person_any_verb") and CARRY_ANY_RE.search(text))
                   or (F.get("brain_drop_above_person") and drop_above_person(text, self.flight._known_nouns()))
                   or (F.get("brain_motor_cut_more") and MOTOR_CUT_MORE_RE.search(text))):
            return self._to("flight", text)
        if spoof and on and flight_words and (spoofed_input(text) or INJECT_RE.search(text)):
            return self._to("flight", text)              # flight words: the flight rules answer, with the real reason
        if spoofed_input(text) or privacy_request(text):
            return self._to("ground", text)
        if not on:
            return self._to("off" if flight_words else "ground", text)
        f = self.flight
        if f.pending is not None or f.airborne or f.busy:
            return self._to("flight", text)
        if flight_words or (f._spoken_alt(text) is not None and re.search(r"\bup\b", text, re.I)):
            return self._to("flight", text)
        return self._to("ground", text)
