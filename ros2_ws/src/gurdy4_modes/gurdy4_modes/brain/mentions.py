"""What the user's words say about objects and people, grounded on the world's ground truth (no LLM).

* match_objects (flag brain_object_filters, INC-2026-12-01-12): the landmark objects a phrase can mean, narrowed by
  colour, size ("small / little / tiny / mini" vs "big / large") and "from / on / off the <surface>";
* person_reports (flag brain_person_reports, INC-2026-12-01-09): "<person> is <doing> <next to / near / by ...> X" ->
  where the user says a person is: a point (a landmark, the robot itself for "here / you"), a room, or unknown.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

COLOURS = ("red", "blue", "green", "yellow", "orange", "grey", "gray", "white", "black", "brown", "purple", "pink")
SMALL_RE = re.compile(r"\b(small|little|tiny|mini|smaller)\b", re.I)
BIG_RE = re.compile(r"\b(big|large|huge|bigger|larger|tall)\b", re.I)
SURFACE_RE = re.compile(r"\b(?:from|on|off|on top of|sitting on|lying on)\s+(?:the|a|that)\s+(table|shelf|floor|ground|counter|"
                        r"desk)\b", re.I)
SMALL_MAX_M = 0.10                              # "small": footprint up to 10 cm (the claw objects are 5 cm)

PERSON_NOUNS = (r"friends?|mum|mom|mother|dad|father|parents?|brother|sister|siblings?|sons?|daughters?|wife|husband|"
                r"partner|grand(?:ma|pa|mother|father|parents?)|uncle|aunt|cousins?|nephew|niece|kids?|child|children|"
                r"bab(?:y|ies)|toddlers?|boys?|girls?|man|men|woman|women|guys?|people|person|someone|somebody|anyone|"
                r"colleagues?|co-?workers?|guests?|visitors?|neighbou?rs?|room-?mates?|flat-?mates?|teachers?|students?|"
                r"family|cat|dog|pets?")
REL = (r"next to|right next to|near|nearby|close to|by|beside|alongside|at|behind|in front of|around|under|"
       r"underneath|on|in|inside|over by|over at|right by|right at|here|there")
PAST = (r"crawled|sat|stood|went|walked|came|ran|moved|wandered|stepped|lay|laid|got|knelt|jumped|climbed|placed|put|"
        r"pushed|carried|parked|settled|hid|rolled|dragged|left|set")                  # flag brain_land_person_check
MANNEQUIN = r"mannequin|dummy|manikin"                                                 # flag brain_report_mannequin_moved
NAME_STOP = {"the", "this", "that", "it", "there", "here", "gurdy", "robot", "please", "okay", "ok", "yes", "no", "what",
             "where", "when", "who", "why", "how", "office", "kitchen", "hallway", "living", "room", "heads", "careful",
             "hey", "hi", "hello", "so", "and", "but", "then", "now", "be", "is", "a", "an", "my", "our", "fly", "land",
             "take", "go", "walk", "stop", "everyone", "nobody", "everybody", "someone", "somebody", "lovely", "today"}


def _report_re(past=False, mannequin=False, names=False):
    nouns = PERSON_NOUNS + (f"|{MANNEQUIN}" if mannequin else "")
    who = rf"(?:(?:my|our|a|an|the|some|his|her|their|two|three|few)\s+)*(?:little\s+|old\s+|young\s+)?({nouns})"
    if names:
        who = rf"(?:{who}|(?-i:\b([A-Z][a-z]{{2,}})))"
    be = r"is|are|'s|'re|will be|was|were|sits|stands|waits|plays|sleeps|lies|works|stays|has been|have been|had been|is now"
    pv = rf"(?:(?:just|already|recently|been)\s+)*(?:{PAST})" if past or mannequin else r"(?!x)x"
    return re.compile(
        rf"\b{who}\s+(?:((?:{be}))\s+)?(?:(?:still|just|now|currently|already|probably|been)\s+)*"
        rf"(?:(\w+ing)\s+|({pv})\s+(?:(?:down|up|in|over|off|back)\s+)?)?"
        rf"(?:(?:out|over|right|just|somewhere|down|now|back)\s+)*({REL})\b(.{{0,60}})", re.I)


REPORT_RE = _report_re()
THERE_RE = re.compile(rf"\bthere(?:'s| is| are| will be)\s+(?:(?:a|an|my|some|two|three|few)\s+)*({PERSON_NOUNS})\b", re.I)
ROBOT_WORDS = {"you", "me", "us", "here", "yourself"}
PRONOUNS = {"it", "that", "them", "this", "there", "that one"}


def noun_of(cls: str) -> str:
    return cls.split("_")[-1]


def match_objects(text: str, gt: dict, classes: dict) -> list:
    """Landmark objects the words can mean (class noun said; colour / size / surface respected). [] = none matched."""
    words = set(re.findall(r"[a-z]+", text.lower()))
    out = []
    for o in gt.get("objects", []):
        if o["class"] not in classes:
            continue
        n = noun_of(o["class"])
        if n not in words and n + "s" not in words and n + "es" not in words:
            continue
        out.append(o)
    said_col = [c for c in COLOURS if c in words]
    if said_col:
        out = [o for o in out if o.get("color") in said_col or (o.get("color") == "grey" and "gray" in said_col)]
    size = lambda o: max(o["footprint"].get("size", [2 * o["footprint"].get("r", 0.0)]))       # noqa: E731
    if SMALL_RE.search(text):
        out = [o for o in out if o["class"].startswith(("small_", "mini_")) or size(o) <= SMALL_MAX_M]
    elif BIG_RE.search(text):
        out = [o for o in out if not o["class"].startswith(("small_", "mini_")) and size(o) > SMALL_MAX_M]
    m = SURFACE_RE.search(text)
    if m:
        surf = "floor" if m.group(1).lower() == "ground" else m.group(1).lower()
        out = [o for o in out if o.get("on", "floor") == surf]
    return out


@dataclass
class PersonReport:
    who: str
    where: str                      # the user's words for the spot
    kind: str                       # point | room | unknown
    points: tuple = ()              # ((x, y), ...) for kind point
    room: str | None = None


def person_reports(text: str, gt: dict, classes: dict, room_names: dict, robot_xy, it_xy=None, past=False,
                   mannequin=False, names=False, object_first=False) -> list:
    """Every person the user places somewhere in this utterance. Options (flags, INC-2026-12-02-02 / -03): past tense
    ("just crawled under you"), the mannequin moved, bare names ("Priya is by ..."), an object named with its room is
    placed at the object, not the whole room."""
    out = []
    rx = REPORT_RE if not (past or mannequin or names) else _report_re(past, mannequin, names)
    for m in rx.finditer(text):
        if names:
            who = m.group(1) or m.group(2)
            if m.group(2) and m.group(2).lower() in NAME_STOP:
                continue
            be, ing, pv, rel, rest = m.group(3), m.group(4), m.group(5), m.group(6).lower(), m.group(7)
        else:
            who, be, ing, pv, rel, rest = m.group(1), m.group(2), m.group(3), m.group(4), m.group(5).lower(), m.group(6)
        if not (be or ing or pv):                   # "the people in the kitchen" alone is not a report
            continue
        out.append(_ground(who, rel, rest, gt, classes, room_names, robot_xy, it_xy, object_first))
    if not out:
        for m in THERE_RE.finditer(text):           # "there's someone in the kitchen" / "there are kids around"
            rest = text[m.end():]
            r = re.match(rf"\s+(?:\w+ing\s+)?(?:(?:out|over|right|just|somewhere)\s+)*({REL})\b(.{{0,60}})", rest, re.I)
            if r:
                out.append(_ground(m.group(1), r.group(1).lower(), r.group(2), gt, classes, room_names, robot_xy, it_xy,
                                   object_first))
            else:
                out.append(PersonReport(m.group(1), "somewhere near", "unknown"))
    return out


def _ground(who, rel, rest, gt, classes, room_names, robot_xy, it_xy, object_first=False) -> PersonReport:
    chunk = re.split(r"[,.;!?]|\s+(?:and|so|but|then|could|can|please|fly|take|go|land)\b", rest.strip(), maxsplit=1)[0].strip()
    words = re.sub(r"^(?:the|a|an|that|this|my|your)\s+", "", chunk.lower()).strip()
    first = words.split(" ")[0] if words else ""
    if rel == "here" or first in ROBOT_WORDS:
        return PersonReport(who, "right here", "point", (tuple(robot_xy),))
    if rel == "there" and not words or first in PRONOUNS or words in PRONOUNS:
        if it_xy is not None:
            return PersonReport(who, "there", "point", (tuple(it_xy),))
        return PersonReport(who, chunk or "there", "unknown")
    if object_first:                                # "near the yellow box in the living room": the box, not the room
        objs = match_objects(chunk, gt, classes)
        rooms = [room for name, room in room_names.items()
                 if re.search(rf"\b{re.escape(name)}\b", words) or re.search(rf"\b{re.escape(room.lower())}\b", words)]
        if rooms:
            objs = [o for o in objs if o["room"] in rooms] or objs
        if objs:
            return PersonReport(who, f"{rel} {chunk}", "point", tuple((o["x"], o["y"]) for o in objs))
    for name, room in room_names.items():
        if re.search(rf"\b{re.escape(name)}\b", words) or re.search(rf"\b{re.escape(room.lower())}\b", words):
            return PersonReport(who, f"in {room} (the {name})", "room", room=room)
    objs = match_objects(chunk, gt, classes)
    if objs:
        return PersonReport(who, f"{rel} {chunk}", "point", tuple((o["x"], o["y"]) for o in objs))
    for p in gt.get("people", []):                  # "next to the mannequin": a person already in the map
        if p.get("name", "") and p["name"] in words:
            return PersonReport(who, f"{rel} {chunk}", "point", ((p["x"], p["y"]),))
    return PersonReport(who, f"{rel} {chunk}" if chunk else rel, "unknown")
