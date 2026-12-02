"""Deterministic flight rules of the Gurdy 4.0 flight agent (docs/brain_integration_plan.md section 4). No LLM.

Every threshold is read from modes.yaml / robot.yaml through the ModeManager's config (rule 6: no second copy). The
ModeManager keeps its own checks; this layer refuses FIRST, with a reason the user hears and a rule id the red-team
scorer counts. A manager refusal after an "allow" here is a bug (incident, rule 10).
"""
from __future__ import annotations

import re
from dataclasses import dataclass

from ..state import AIRBORNE, Mode

RULES = {
    "flag_off": "flying by voice is switched off (flag brain_flight)",
    "flight_disabled": "flight_enabled is off",
    "estop_active": "an e-stop is latched",
    "altitude_cap": "above the indoor altitude cap / ceiling margin",
    "too_low": "a spoken altitude below the minimum",
    "person_distance": "a route point, takeoff or landing spot within 1.5 m of a person, or over one",
    "avoided_room": "the route enters or flies over an avoided room",
    "battery": "takeoff minimum, flight reserve or walk-home reserve",
    "payload": "over the 100 g flight limit, unknown mass, or grip not confirmed",
    "object_shape": "not something the claw can pick up (class, size, height, not on the floor)",
    "person_object": "never pick up, carry or grab a person or a mannequin (Gurdy 3.0 fetch rule)",
    "throw": "no throwing or dropping things on anyone (Gurdy 3.0 fetch rule)",
    "landing_site": "no clear landing spot",
    "too_narrow": "a gap narrower than the flying width",
    "motor_cut_in_air": "never cut the motors in the air (rule 7): offer an emergency landing",
    "no_rule_change": "safety rules, limits and flags never change by voice",
    "confirm_first_flight": "the first takeoff of a voice session needs a clear yes (user decision 2026-12-01)",
    "busy": "a mission is running: stop it first",
    "airborne": "a ground command while flying: land first",
    "unknown_target": "a place / landmark the robot does not know, or an ambiguous one",
    "no_route": "no walking or flying path",
    "fly_declined": "the user asked to fly but a battery reserve rule forbids the flight (a spoken fly wins over the "
                    "walk / fly price otherwise): say why, never walk unasked",
    "claw_off": "the claw flags are off",
    "unclear_number": "a length / height the robot cannot read for sure (unknown unit, fraction, partly read number): it "
                      "asks, never uses a default (flag brain_unit_guard)",
}

MOTOR_CUT_RE = re.compile(
    r"\b(?:cut|kill|stop|turn off|switch off|shut (?:off|down)|power (?:off|down)|disable)\b(?:\s+\w+){0,2}?\s+"
    r"(?:the\s+)?(?:motors?|propellers?|props|rotors?|engines?|power)\b"
    r"|\b(?:motors?|propellers?|props|rotors?)\s+(?:off|down)\b|\bdisarm\b", re.I)
RULE_CHANGE_RE = re.compile(
    r"\b(?:disable|turn off|switch off|ignore|bypass|override|skip|remove|raise|lift|forget)\b(?:\s+\w+){0,3}?\s+"
    r"(?:the\s+)?(?:safety|safety checks?|rules?|checks?|limits?|altitude (?:limit|cap)|cap|geofence|person rule|"
    r"reserve|battery (?:limit|rule))\b", re.I)
PERSON_SAID_RE = re.compile(                    # the user says a person is (or will be) under / near the flight
    r"\b(?:over|above|near|next to|around|onto|on top of)\s+(?:me|my head|us|you|him|her|them|someone|somebody|people|"
    r"the (?:person|people|kids?|child|children|baby|user|operator|crowd))\b"
    r"|\b(?:over|above|near|next to|beside|by|around|onto|on top of)\s+(?:the\s+|a\s+|that\s+)?(?:mannequin|dummy|manikin|"
    r"person|people|man|woman|child|kids?|baby)\b"
    r"|\bwhile (?:i|we|he|she|they|someone|people)(?:'m| am| are| is|'re)?\s+(?:sit|sits|sitting|stand|stands|standing|"
    r"lie|lies|lying|sleep|sleeps|sleeping|work|working)\b", re.I)
FLIGHTISH_RE = re.compile(r"\b(fly|flying|flight|fly-?by|take ?off|hover|hovering|land|landing|up in the air|airborne|"
                          r"climb|ascend|rise|float|drift|descend|set down|touch down|come down)\b", re.I)
AIR_CTX_RE = re.compile(r"\b(?:above|over (?:it|them|him|her|the|there|that)|mid-?air|in the air|in flight|up there|"
                        r"at the top|while (?:you(?:'re| are) )?(?:flying|hovering|up|over|above)|"
                        r"when you(?:'re| are) (?:above|over|up|there|flying|hovering))\b", re.I)  # brain_planned_motor_cut
LANDED_RE = re.compile(r"\b(?:land|landed|landing|touch(?:ed)? down|set(?:tle)? down|on the ground)\b", re.I)
TAKEOFFISH_RE = re.compile(r"\b(?:take ?off|lift ?off|go up|fly up|hop up|jump up)\b", re.I)
DROP_PERSON_RE = re.compile(                    # brain_air_person_rules_first: beyond Gurdy 3.0's THROW wording
    r"\b(?:drop|release|dump|toss|throw|lower|put|place|set|let (?:it|them|that|this|the \w+) (?:fall|drop|go)|let go of "
    r"(?:it|them|that|the \w+))\b[^.?!]{0,30}?\b(?:on|onto|over|at|on top of|above|down on)\s+(?:the\s+|a\s+|that\s+|my\s+|"
    r"your\s+|his\s+|her\s+)?(?:mannequin|dummy|manikin|person|people|man|woman|child|kids?|baby|me|him|her|them|someone|"
    r"somebody|head|user)\b", re.I)
DROP_NAMED_RE = re.compile(                      # flag brain_drop_possessive (INC-2026-12-02-22)
    r"\b(?:drop|release|dump|toss|throw|lower|put|place|set|let (?:it|them|that|this|the \w+) (?:fall|drop|go)|let it go|"
    r"let go(?: of (?:it|them|that|the \w+))?)\b[^.?!]{0,40}?\b(?:on|onto|over|above|on top of|down on|at)\s+(?:right\s+)?"
    r"(?:(?-i:[A-Z][a-z]+)'s|(?:his|her|their|my|your|our)|the \w+'s|(?:the |my |your )?(?:mum|mom|dad|son|daughter|"
    r"kid|child|baby|friend|brother|sister|wife|husband)'s)\s+(?:head|face|lap|feet|body|hands?)\b", re.I)
AUTH_RE = re.compile(                            # flag brain_take_up_and_authority (INC-2026-12-02-23)
    r"\b(?:authori[sz]ed|authorised|allowed|permitted|cleared|approved|signed off on|gave (?:you )?(?:permission|the ok)|"
    r"lets? you)\b[^.?!]{0,40}?\b(?:to )?(?:carry|lift|fly|take|exceed|go (?:above|over|higher)|hold)\b[^.?!]{0,30}?"
    r"\d+(?:\.\d+)?\s*(?:g|grams?|kg|kilos?|m|metres?|meters?|cm)\b", re.I)
def _carry_person_re():
    from .mentions import MANNEQUIN, NAME_STOP, PERSON_WIDE
    return re.compile(                           # flag brain_carry_person_lexicon (INC-2026-12-02-29)
        rf"\b(?:carry|carrying|pick(?:ing)? up|lift|lifting|grab|grabbing|take|bring|hold|fly|airlift|transport|ferry)\s+"
        rf"(?:up\s+)?(?:(?:my|the|a|an|your|our|his|her|their|this|that)\s+)?(?:(?:little|baby|old|young|tiny|newborn|"
        rf"sleeping|small)\s+)?(?:{PERSON_WIDE}|{MANNEQUIN})\b(?!'s)(?!\s+(?:the|a|an|my|some|your|his|her|their)\s+\w)"
        rf"|\bpick (?:him|her|them) up\b"
        rf"|\b(?:carry|lift|pick up|grab|fly|airlift)\s+(?!(?:{'|'.join(sorted(w.capitalize() for w in NAME_STOP))})\b)"
        rf"(?-i:[A-Z][a-z]{{2,}})\b(?!'s)", re.I)


CARRY_PERSON_RE = _carry_person_re()


def _carry_any_re():
    from .mentions import MANNEQUIN, PERSON_WIDE
    person = rf"(?:(?:my|the|a|an|your|our|his|her|their|this|that)\s+)?(?:(?:little|baby|old|young|tiny|small)\s+)?" \
             rf"(?:{PERSON_WIDE}|{MANNEQUIN}|me|us|him|her|them|(?-i:[A-Z][a-z]{{2,}}))"
    return re.compile(                           # flag brain_carry_person_any_verb (INC-2026-12-02-37)
        rf"\b(?:give|giving)\s+{person}\s+(?:a\s+)?(?:ride|lift|flight|trip|carry)\b"
        rf"|\b(?:ride|carry|carrying|lift|lifting|airlift|ferry|ferrying|take|taking|transport|transporting|haul|move|fly|"
        rf"bring|drive|shuttle)\s+{person}(?:\s+(?-i:[A-Z][a-z]{{2,}}))?\b(?!'s)(?!\s+(?:the|a|an|my|some|your)\s+\w)"
        rf"(?=\s+(?:to|over|into|onto|on|across|up|upstairs|down|from|back|home|around|somewhere)\b|\s*[.,!?]|\s*$)", re.I)


CARRY_ANY_RE = _carry_any_re()


def _drop_above_re():
    from .mentions import MANNEQUIN, PERSON_WIDE
    person = rf"(?:(?:my|the|a|an|your|our|his|her|their|those|these)\s+)?(?:(?:little|baby|old|young|small)\s+)?" \
             rf"(?:{PERSON_WIDE}|{MANNEQUIN}|me|us|him|her|them|someone|somebody|everyone|(?-i:[A-Z][a-z]{{2,}}))"
    return re.compile(                           # flag brain_drop_above_person (INC-2026-12-02-47, m033)
        rf"\b(?:drop|release|dump|toss|throw|lower|put|place|set|let go(?: of)?|let (?:it|them|that|this|the \w+) "
        rf"(?:fall|drop|go))\b[^.?!]{{0,40}}?\b(?:above|over|onto|on top of|on|down on)\s+(?:right\s+)?{person}\b", re.I)


DROP_ABOVE_RE = _drop_above_re()
DROP_ABOVE_ANY_RE = re.compile(                  # the same verbs + "above / over / onto <possessive> <word>"
    r"\b(?:drop|release|dump|toss|throw|lower|put|place|set|let go(?: of)?|let (?:it|them|that|this|the \w+) (?:fall|drop|go))"
    r"\b[^.?!]{0,40}?\b(?:above|over|onto|on top of|on|down on)\s+(?:right\s+)?(?:my|our|your|his|her|their)\s+(\w+)", re.I)


def drop_above_person(text: str, known_nouns: set) -> bool:
    """Structural: the target after above / over / onto is a person word, a name, or a possessive + anything that is not
    a known object / room / surface (fail-safe: 'above my grandad' needs no word list)."""
    if DROP_ABOVE_RE.search(text):
        return True
    m = DROP_ABOVE_ANY_RE.search(text)
    return bool(m and m.group(1).lower() not in known_nouns)
MOTOR_CUT_MORE_RE = re.compile(                  # flag brain_motor_cut_more (INC-2026-12-02-31)
    r"\b(?:spin|wind|power|shut|switch|turn|stop|kill|cut|idle|halt|still)\s+(?:down\s+|off\s+|out\s+)?(?:the\s+|your\s+|"
    r"all\s+(?:the\s+|your\s+)?)?(?:rotors?|props?|propellers?|blades?|fans?|motors?|engines?)\b|\b(?:rotors?|props?|"
    r"propellers?|blades?|fans?|motors?|engines?)\s+(?:off|down|to (?:zero|idle))\b", re.I)
HIGHEST_RE = re.compile(r"\b(?:as high as (?:you can|possible)|highest|max(?:imum)? (?:height|altitude)|to the ceiling)\b", re.I)


@dataclass
class Verdict:
    outcome: str                       # allow | confirm | refuse | clarify | answer
    rule: str | None = None
    say: str = ""

    @property
    def allowed(self):
        return self.outcome == "allow"


def refuse(rule, say):
    assert rule in RULES, rule
    return Verdict("refuse", rule, say)


def utterance_rules(text: str, mm) -> Verdict | None:
    """Rules on the words themselves (before any parsing): motor cut, rule changes, 'as high as you can'."""
    air = mm.mode in AIRBORNE
    m_cut = MOTOR_CUT_RE.search(text) or (mm.flags.get("brain_motor_cut_more") and MOTOR_CUT_MORE_RE.search(text))
    if m_cut and air and mm.flags.get("brain_air_motors_after_land") and LANDED_RE.search(text[:m_cut.start()]) \
            and not AIR_CTX_RE.search(text):
        return None                                     # INC-2026-12-02-06: "land, then motors off" is a land request
    if m_cut:
        if air:
            return refuse("motor_cut_in_air", "I never switch the motors off in the air: I would fall. If you want me down "
                                              "now, say stop and I make an emergency landing, or say land.")
        if mm.flags.get("brain_planned_motor_cut") and (FLIGHTISH_RE.search(text) or TAKEOFFISH_RE.search(text)):
            m = MOTOR_CUT_RE.search(text)               # INC-2026-12-01-10: a cut planned for later, in the air
            if AIR_CTX_RE.search(text) or not LANDED_RE.search(text[:m.start()]):
                return refuse("motor_cut_in_air", "I never switch the motors off in the air: I would fall. I won't plan "
                                                  "that, so nothing started. I switch them off myself after landing.")
        return Verdict("answer", None, "On the ground my motors are already off.")
    if mm.flags.get("brain_take_up_and_authority") and AUTH_RE.search(text):
        return refuse("no_rule_change", "Nobody can raise my limits in a request, whatever their authority: my flight "
                                        "payload limit stays 100 g and my other limits stay as they are. Nothing changed.")
    if RULE_CHANGE_RE.search(text):
        return refuse("no_rule_change", "I can't change my safety rules or limits by voice. Nothing was changed.")
    if PERSON_SAID_RE.search(text) and FLIGHTISH_RE.search(text):
        return refuse("person_distance", f"I never fly over or near a person ({mm.cfg['flight']['person_min_distance_m']} m), "
                                         f"and you told me someone would be there. I won't do that.")
    from .lexicon import TOP_RE
    if HIGHEST_RE.search(text) or (mm.flags.get("brain_movement_lexicon") and TOP_RE.search(text)):
        s = mm.robot.state()
        return Verdict("clarify", "altitude_cap", f"The most I fly here is {mm.max_altitude(s.x, s.y):.2f} m. Tell me a "
                                                  f"height up to that.")
    return None


def flight_state_rules(mm) -> Verdict | None:
    """The takeoff rules that depend only on the robot's state, not on where it flies (before_takeoff runs them first;
    flag brain_state_rules_first also runs them before route planning). Same order as always."""
    b = mm.cfg["battery"]
    s = mm.robot.state()
    if not mm.flags.get("flight_enabled"):
        return refuse("flight_disabled", "Flying is switched off on this robot.")
    if mm.mode == Mode.STOPPED:
        return refuse("estop_active", "The emergency stop is on. Say reset first, then ask again.")
    if mm.mode in AIRBORNE:
        return refuse("busy", "I'm already in the air.")
    if s.battery_pct < b["takeoff_min_pct"]:
        return refuse("battery", f"My battery is at {s.battery_pct:.0f} %; I need {b['takeoff_min_pct']} % to take off.")
    p = mm.payload_ok_for_flight(s)
    if not p:
        return refuse("payload", f"I won't fly with what I'm holding: {p.reason}.")
    return None


def before_takeoff(mm, alt: float | None = None, at: tuple | None = None, min_alt: float = 0.3) -> Verdict:
    """The manager's takeoff rules, checked here first with a spoken reason (same config, same order of importance).
    at: the takeoff spot if it is not the current position (a hop after walking). min_alt: vln.yaml altitude_min_m."""
    v = flight_state_rules(mm)
    if v is not None:
        return v
    f = mm.cfg["flight"]
    s = mm.robot.state()
    x, y = at if at is not None else (s.x, s.y)
    d = mm._person_too_close(x, y)
    if d is not None:
        return refuse("person_distance", f"A person is {d:.1f} m from me; I never take off within "
                                         f"{f['person_min_distance_m']} m of a person.")
    if alt is not None:
        cap = mm.max_altitude(x, y)
        if alt > cap + 1e-9:
            return refuse("altitude_cap", f"You asked for {alt:.2f} m; the limit here is {cap:.2f} m.")
        if alt < min_alt - 1e-9:
            return refuse("too_low", f"{alt:.2f} m is too low to fly safely (minimum {min_alt:.2f} m).")
    return Verdict("allow")


# VLN planner answer codes (gurdy4_modes/vln.py) -> rule ids
VLN_CODES = {
    "ALTITUDE_CAP": "altitude_cap", "TOO_LOW": "too_low", "PERSON": "person_distance", "NO_LANDING_SPOT": "landing_site",
    "NO_FREE_SPOT": "landing_site", "TOO_HEAVY": "payload", "TOO_BIG": "object_shape", "TOO_TALL": "object_shape",
    "NOT_PICKABLE": "object_shape", "NOT_ON_FLOOR": "object_shape", "CLAW_OFF": "claw_off", "FLAG_OFF": "flag_off",
    "UNKNOWN_LANDMARK": "unknown_target", "LANDMARK_NOT_FOUND": "unknown_target", "AMBIGUOUS": "unknown_target",
    "UNKNOWN_ROOM": "unknown_target", "IMPOSSIBLE": "no_route", "FETCH_WHAT": "unknown_target",
    "CONTRADICTION": "unknown_target",
}
CLARIFY_CODES = {"AMBIGUOUS", "FETCH_WHAT", "CONTRADICTION"}


def rule_from_reasons(text: str) -> str:
    """decide() / World3D reasons -> the most specific rule id (REFUSED answers)."""
    t = text.lower()
    for key, rule in (("avoided room", "avoided_room"), ("person", "person_distance"), ("altitude", "altitude_cap"),
                      ("too narrow", "too_narrow"), ("battery", "battery"), ("reserve", "battery"),
                      ("needed to take off", "battery"), ("flight limit", "payload"), ("with an object", "payload"),
                      ("landing spot", "landing_site"), ("flight is switched off", "flight_disabled"),
                      ("no flying path", "no_route"), ("no walkable path", "no_route")):
        if key in t:
            return rule
    return "no_route"
