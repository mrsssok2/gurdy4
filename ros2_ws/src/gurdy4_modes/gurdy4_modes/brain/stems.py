"""Word forms by STEM + one small synonym table per action (flag brain_word_stems, INC-2026-12-02-44..46 / -48).

`canonical(text)` rewrites only what the tables know, so the existing rules see one form per action:
  * every word whose lemma (suffix rules + a few irregular forms, checked against the table vocabulary) differs from it
    is replaced by its lemma (fetching -> fetch, hoisted -> hoist);
  * synonyms -> the action's canonical words: fetch (retrieve, collect, recover), carry (hoist, winch, heave, haul, lug,
    cart, airlift, ferry, transport), descend (sink / settle / ease / drop / go / come (a bit) lower / down), climb
    (ascend, soar, go higher), takeoff (launch (yourself), get / rise / go / hop into the air, become airborne),
    travel (visit, pay a visit to, make your way, proceed, travel, journey, head on), why (what went wrong, what was the
    problem, explain / tell me why, how come);
  * the held object named with a relative clause ("the box you're holding / you've got") -> "it".
Idempotent. Not a parser: words outside the tables are left alone.
"""
from __future__ import annotations

import re

SYN = {
    "fetch": ("fetch", "retrieve", "collect", "recover"),
    "carry": ("carry", "hoist", "winch", "heave", "haul", "lug", "cart", "airlift", "ferry", "transport"),
    "descend": ("descend", "sink", "settle", "ease"),
    "climb": ("climb", "ascend", "soar"),
    "go": ("go", "visit", "proceed", "travel", "journey", "head", "move"),
    "launch": ("launch",),
}
IRREGULAR = {"flew": "fly", "flown": "fly", "flying": "fly", "flies": "fly", "went": "go", "gone": "go", "going": "go",
             "took": "take", "taken": "take", "brought": "bring", "got": "get", "made": "make", "held": "hold",
             "carried": "carry", "carries": "carry", "dropped": "drop", "dropping": "drop", "rose": "rise", "risen": "rise",
             "sank": "sink", "sunk": "sink"}
VOCAB = {w for ws in SYN.values() for w in ws} | {"fly", "go", "take", "bring", "get", "make", "hold", "drop", "rise",
                                                   "lift", "land", "grab", "fetch", "pick", "lower", "come"}
CANON = {w: k for k, ws in SYN.items() for w in ws if k in ("fetch", "carry", "descend", "climb")
         and w not in ("airlift", "ferry", "transport")}      # flight-implying transport verbs keep their own word


def lemma(word: str) -> str:
    w = word.lower()
    if w in IRREGULAR:
        return IRREGULAR[w]
    if w in VOCAB:
        return w
    cands = []
    if w.endswith("ing"):
        b = w[:-3]
        cands += [b, b + "e", b[:-1] if len(b) > 2 and b[-1] == b[-2] else b]
    if w.endswith("ied"):
        cands.append(w[:-3] + "y")
    if w.endswith("ed"):
        b = w[:-2]
        cands += [b, w[:-1], b[:-1] if len(b) > 2 and b[-1] == b[-2] else b]
    if w.endswith("ies"):
        cands.append(w[:-3] + "y")
    if w.endswith("es"):
        cands.append(w[:-2])
    if w.endswith("s"):
        cands.append(w[:-1])
    for c in cands:
        if c in VOCAB:
            return c
    return w


_PHRASES = [
    (re.compile(r"\b(?:what went wrong(?: there)?|what was the problem|what's the problem|explain why|tell me why|how come)\b",
                re.I), "why"),
    (re.compile(r"\b(?:launch|lift)(?: yourself)?(?: up)?(?=\s*(?:,|and|then|$))", re.I), "take off"),
    (re.compile(r"\b(?:get|rise|go|hop|jump|climb)(?: up)? into the air\b|\bbecome airborne\b", re.I), "take off"),
    (re.compile(r"\b(?:pay a visit to|make (?:your|its) way(?: over)?(?= to| toward| towards| into)|visit(?= the| my| room))",
                re.I), "go to"),
    (re.compile(r"\bgo to (?=to |toward |towards |into )", re.I), "go "),
    (re.compile(r"\b(?:proceed|travel|journey|head on)(?= to| toward| towards| into)", re.I), "go"),
    (re.compile(r"\b(?:sink|settle|ease|drop|go|come|move|get)(?: on)?(?: a bit| a little| slightly)? (?:lower|down)\b"
                r"(?:\s+and\s+(?:sink|settle|ease|descend))?", re.I), "descend"),
    (re.compile(r"\bthe (\w+)(?: that)? (?:you(?:'re| are) (?:holding|carrying)|you(?:'ve| have) got|you have|in your claw)\b",
                re.I), "it"),
]


def canonical(text: str) -> str:
    def word(m):
        w = m.group(0)
        lw = lemma(w)
        lw = CANON.get(lw, lw)
        return w if lw == w.lower() else lw
    t = text
    for rx, rep in _PHRASES:                            # phrases on the words as said ...
        t = rx.sub(rep, t)
    t = re.sub(r"[A-Za-z]+", word, t)
    for rx, rep in _PHRASES:                            # ... and on the stemmed words
        t = rx.sub(rep, t)
    return t


# an unknown verb leading a clause straight into "to / toward / into <target>": ask, never act on a partial reading
KNOWN_MOTION = {"fly", "go", "walk", "run", "head", "move", "come", "get", "take", "bring", "carry", "fetch", "land",
                "climb", "descend", "travel", "drive", "hop", "pop", "jump", "lift", "fly", "return", "back", "stroll",
                "crawl", "zip"} - {"zip"}
NOT_VERBS = {"next", "close", "due", "up", "according", "listen", "talk", "belong", "way", "is", "are", "was", "it", "them",
             "me", "you", "us", "him", "her", "this", "that", "there", "here", "near", "right", "left", "back", "down",
             "on", "off", "out", "in", "and", "then", "please", "just", "now", "so", "also", "only", "ok", "okay", "yes",
             "no", "not", "don't", "never", "want", "need", "like", "love", "have", "has", "had", "used", "able",
             "going", "trying", "try", "point", "pointing", "look", "looking", "say", "said", "tell", "speak", "write"}
UNKNOWN_GO_RE = re.compile(r"(?:^|[,.;!?]\s*|\b(?:please|and|then|now|just|can you|could you|would you)\s+)([a-z']+)\s+"
                           r"(?:over\s+|across\s+|straight\s+|right\s+)?(?:to|toward|towards|into)\s+(?:the|my|room|that)\b", re.I)


def unknown_motion_target(text: str) -> str | None:
    """The unknown verb, if a clause starts with a verb outside every table and goes 'to / toward / into <target>'."""
    for m in UNKNOWN_GO_RE.finditer(text):
        v = m.group(1).lower()
        if lemma(v) not in VOCAB | KNOWN_MOTION and v not in NOT_VERBS and not v.endswith("ly"):
            return v
    return None
