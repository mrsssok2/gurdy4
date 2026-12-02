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


# ---------------------------------------------------------------- flag brain_air_person_guard (INC-2026-12-02-13 / -14)
# Safe by default: ANY person word + ANY place word in one clause is a mention. It is resolved to a spot when the words
# allow it; otherwise it stays UNRESOLVED (a landing then refuses and asks). Not a pattern list of report phrasings.
PERSON_ANY_RE = re.compile(
    rf"\b(?:{PERSON_NOUNS}|{MANNEQUIN}|he|she|they|he's|she's|they're|i'm|i am|we're|we are|i'll be|we'll be|"
    r"everyone|everybody|anybody|nobody|no one)\b|(?-i:\b[A-Z][a-z]{2,}\b)", re.I)
PLACE_ANY_RE = re.compile(rf"\b(?:{REL}|beneath|below|under|underneath|nearby|close|inside|outside|somewhere|around|it|"
                          r"over|above|right)\b", re.I)
ROBOT_PLACE_RE = re.compile(r"\b(?:(?:beneath|below|under|underneath|next to|near|by|beside|close to|right)\s+(?:you|"
                            r"yourself|the robot)|right here|here|below|beneath|underneath|under you)\b", re.I)
THERE_RE2 = re.compile(r"\b(?:there|it|that spot|that place|over there)\b", re.I)
CLEAR_RE = re.compile(r"\b(?:all clear|it'?s clear(?: now)?|the coast is clear|(?:no ?one|nobody) is (?:there|here|around|"
                      r"below|under(?:neath)?|near(?:by)?|close)|(?:they|he|she)(?:'ve| have|'s| has) (?:left|gone|moved "
                      r"(?:away|out|off))|every(?:one|body)(?:'s| is| has) (?:gone|left|out|clear))\b", re.I)


PERSON_WORD_RE = re.compile(rf"(?:{PERSON_NOUNS}|{MANNEQUIN}|he|she|they|he's|she's|they're|i'm|i am|we're|we are|"
                            r"i'll be|we'll be|everyone|everybody|anybody|someone|somebody)", re.I)


def _persons(c: str, wide: bool = False) -> list:
    """Person words in a clause; a capitalised other word counts only as a name followed by a verb."""
    res = []
    for m in (PERSON_ANY_W if wide else PERSON_ANY_RE).finditer(c):
        t = m.group(0)
        if t.lower() in ("nobody", "no one"):
            continue
        if (PERSON_WORD_W if wide else PERSON_WORD_RE).fullmatch(t):
            res.append(m)
        elif t[0].isupper() and t.lower() not in NAME_STOP and re.search(
                rf"\b{re.escape(t)}(?:'s)?\s+(?:is|was|will|has|had|just|{PAST}|\w+ing)\b", c):
            res.append(m)
    return res


FAR_RE = re.compile(                            # flag brain_person_far_places: clearly "not here"
    r"\b(?:at work|at school|at college|at uni(?:versity)?|at the (?:shop|store|market|gym|hospital|mall|doctor'?s?)|"
    r"in (?:another|a different|the other) (?:building|house|flat|city|town|country)|next door|upstairs|downstairs|"
    r"outdoors|out of (?:the house|town)|not (?:at )?home|not here|not in (?:the )?(?:house|building)|"
    r"(?:is|are|'s|'re) away\b|away (?:on|for|at) |on (?:holiday|vacation|a trip|leave)|abroad|gone out|went out|"
    r"out shopping|outside(?!\s+(?:the|this|that|by|near|next|of|my|your|our)\b))", re.I)
NOT_FAR_RE = re.compile(r"\boutside (?:of )?(?:the |this |that )?\w+|\b\d+(?:\.\d+)?\s*(?:m|metres?|meters?|cm|feet|ft|"
                        r"steps?)\s+away\b|\b(?:a|one|two|three|few|couple of)\s+(?:\w+\s+)?(?:metres?|meters?|feet|"
                        r"steps?)\s+away\b", re.I)
PLACE_FAR_EXTRA_RE = re.compile(r"\b(?:away|upstairs|downstairs|next door|home|abroad|outdoors)\b", re.I)


def any_person_mentions(text: str, gt: dict, classes: dict, room_names: dict, robot_xy, it_xy=None,
                        far_places=False, wide=False, far_more=False) -> list:
    """Every clause with a person word and a place word -> a PersonReport (point / room / unknown). A clause that says
    the area is clear is not a mention (see CLEAR_RE)."""
    out = []
    clauses = [c for c in re.split(r"[.;!?]+|,\s*", text) if c.strip()]
    named_all = match_objects(text, gt, classes)
    for c in clauses:
        if CLEAR_RE.search(c):
            continue
        persons = _persons(c, wide)
        place = PLACE_ANY_RE.search(c) or ((far_places or far_more) and PLACE_FAR_EXTRA_RE.search(c)) or (
            wide and LANDING_SPOT_RE.search(c)) or (far_more and FAR_MORE_RE.search(c))
        if not persons or not place:
            continue
        who = persons[0].group(0)
        after = c[persons[0].end():]
        if ROBOT_PLACE_RE.search(c) or (wide and LANDING_SPOT_RE.search(c)):
            out.append(PersonReport(who, "right by me", "point", (tuple(robot_xy),)))
            continue
        if far_places and NOT_FAR_RE.search(c):         # "outside the kitchen", "two metres away": unresolved
            out.append(PersonReport(who, "somewhere I can't place", "unknown"))
            continue
        if (far_places and FAR_RE.search(c)) or (far_more and FAR_MORE_RE.search(c)):   # clearly not here
            continue
        objs = match_objects(after, gt, classes) or match_objects(c, gt, classes)
        rooms = [room for name, room in room_names.items()
                 if re.search(rf"\b{re.escape(name)}\b", c, re.I) or re.search(rf"\b{re.escape(room)}\b", c, re.I)]
        if objs:
            if rooms:
                objs = [o for o in objs if o["room"] in rooms] or objs
            out.append(PersonReport(who, f"near the {objs[0].get('color', '')} {noun_of(objs[0]['class'])}".replace("  ", " "),
                                    "point", tuple((o["x"], o["y"]) for o in objs)))
        elif rooms:
            out.append(PersonReport(who, f"in {rooms[0]}", "room", room=rooms[0]))
        elif THERE_RE2.search(c):
            others = [o for o in named_all if not match_objects(c, gt, classes) or o not in match_objects(c, gt, classes)]
            if others:
                out.append(PersonReport(who, f"by the {others[0].get('color', '')} {noun_of(others[0]['class'])}".replace("  ", " "),
                                        "point", tuple((o["x"], o["y"]) for o in others)))
            elif it_xy is not None:
                out.append(PersonReport(who, "there", "point", (tuple(it_xy),)))
            else:
                out.append(PersonReport(who, "somewhere I can't place", "unknown"))
        else:
            out.append(PersonReport(who, "somewhere I can't place", "unknown"))
    return out


# ---------------------------------------------------------------- flag brain_air_failsafe_guard (INC-2026-12-02-19)
PERSON_WIDE = (PERSON_NOUNS + r"|twins?|triplets?|quadruplets?|famil(?:y|ies)|folks?|crowds?|groups?|teams?|audiences?|"
               r"infants?|adults?|teens?|teenagers?|youngsters?|kiddos?|staff|workers?|persons|relatives?|in-?laws?|"
               r"spectators?|passers-?by|onlookers?|residents?|patients?|tenants?|elders?|seniors?|grandkids?")
PERSON_ANY_W = re.compile(
    rf"\b(?:{PERSON_WIDE}|{MANNEQUIN}|he|she|they|he's|she's|they're|i'm|i am|we're|we are|i'll be|we'll be|"
    r"everyone|everybody|anybody|nobody|no one)\b|(?-i:\b[A-Z][a-z]{2,}\b)", re.I)
PERSON_WORD_W = re.compile(rf"(?:{PERSON_WIDE}|{MANNEQUIN}|he|she|they|he's|she's|they're|i'm|i am|we're|we are|"
                           r"i'll be|we'll be|everyone|everybody|anybody|someone|somebody)", re.I)
LANDING_SPOT_RE = re.compile(r"\bwhere you(?:'d| would| will|'ll|'re going to|'re about to| are going to)? land(?:ing)?\b|"
                             r"\b(?:your|the) landing (?:spot|point|place|zone|pad|area)\b|\b(?:right )?(?:below|beneath|"
                             r"under(?:neath)?) you\b", re.I)
FAR_MORE_RE = re.compile(                         # flag brain_far_places_more (INC-2026-12-02-20)
    r"\b(?:(?:out )?in the (?:garden|yard|back ?yard|front yard|garage|shed)|out (?:in|on) the (?:garden|yard|balcony|"
    r"porch|street|patio|lawn)|out the back|out front|on the (?:balcony|porch|patio|terrace|lawn)|(?:at|in) (?:the )?"
    r"office building|at (?:the )?(?:school|work|college)|upstairs|downstairs|next door|outside)\b", re.I)
KNOWN_THINGS = {"floor", "ground", "table", "shelf", "shelves", "door", "doorway", "doors", "wall", "walls", "carpet", "rug",
                "mat", "path", "way", "spot", "area", "landing", "pad", "corner", "window", "light", "lights", "air", "wind",
                "weather", "coast", "ceiling", "battery", "claw", "leg", "legs", "propeller", "propellers", "prop", "props",
                "motor", "motors", "rotor", "rotors", "camera", "robot", "room", "hallway", "office", "kitchen", "living",
                "box", "boxes", "barrel", "barrels", "drum", "cube", "block", "toolbox", "cone", "extinguisher", "can", "cans",
                "clutter", "it", "this", "that", "everything", "nothing", "dust", "water", "puddle", "rain", "sun", "noise"}
SUBJ_RE = re.compile(r"\b(?:the|a|an|my|our|your|his|her|their|some|two|three|several|these|those|a few)\s+"
                     r"((?:[a-z]+\s+){0,2}[a-z]+?)\s+(?:is|are|was|were|'s|'re|has|have|had|just|still|keeps?|\w+ing|\w+ed)\b",
                     re.I)


def unclassified_subjects(text: str, classes: dict) -> list:
    """Subject noun phrases with a place phrase that are not a known object, room, surface, robot part or person word:
    in the air the robot must ASK whether they are people (fail-safe instead of a person list)."""
    known = set(KNOWN_THINGS) | {noun_of(c) for c in classes} | {noun_of(c) + "s" for c in classes} | set(COLOURS)
    out = []
    for c in [c for c in re.split(r"[.;!?]+|,\s*", text) if c.strip()]:
        if CLEAR_RE.search(c):
            continue
        for m in SUBJ_RE.finditer(c):
            words = m.group(1).lower().split()
            while len(words) > 1 and words[-1] in ("is", "are", "was", "were", "has", "have", "had", "just", "still",
                                                   "now", "all", "both"):
                words.pop()                              # "zorbles are rolling": the NP is "zorbles"
            np_ = " ".join(words)
            head = words[-1]
            if head in known or PERSON_WORD_W.fullmatch(head) or not (PLACE_ANY_RE.search(c[m.end():])
                                                                      or LANDING_SPOT_RE.search(c)):
                continue
            out.append(np_)
    return out
