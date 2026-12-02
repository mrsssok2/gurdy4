"""Numbers in words -> digits, ONLY right before a length unit (flag brain_number_words, INC-2026-12-01-08).

"climb to four metres" -> "climb to 4 metres", "one point eight m" -> "1.8 m", "half a metre" -> "0.5 metre",
"one and a half metres" / "a metre and a half" -> "1.5 metres". Words not followed by a unit ("take the one on the
left", "two boxes") are left alone, so nothing else the parsers read changes.
"""
from __future__ import annotations

import re

ONES = {w: i for i, w in enumerate("zero one two three four five six seven eight nine ten eleven twelve thirteen "
                                   "fourteen fifteen sixteen seventeen eighteen nineteen".split())}
ONES["oh"] = 0
TENS = {w: 10 * (i + 2) for i, w in enumerate("twenty thirty forty fifty sixty seventy eighty ninety".split())}
UNIT = r"(?:m|metres?|meters?|cm|centimet(?:re|er)s?|mm|millimet(?:re|er)s?)"
WORD = r"(?:" + "|".join(sorted(list(ONES) + list(TENS) + ["hundred", "point", "and", "a", "half"], key=len,
                                reverse=True)) + r")"
SPAN_RE = re.compile(rf"\b((?:{WORD}[\s-]+)*?{WORD})\s+({UNIT})\b(\s+and\s+a\s+half\b)?", re.I)


def _value(words: list) -> float | None:
    """Parse a list of number words; None if it is not one number."""
    if words in (["a"], ["one"]):
        return 1.0
    if words == ["half", "a"]:
        return 0.5
    half = 0.0
    if words[-3:] == ["and", "a", "half"]:
        words, half = words[:-3], 0.5
    if "point" in words:
        i = words.index("point")
        whole, frac = words[:i], words[i + 1:]
        if not frac or any(w not in ONES or ONES[w] > 9 for w in frac):
            return None
        w = _int(whole) if whole else 0
        return None if w is None else float(f"{w}." + "".join(str(ONES[f]) for f in frac))
    v = _int(words)
    return None if v is None else v + half


def _int(words: list) -> int | None:
    """'seventy' 70, 'twenty five' 25, 'one hundred and eighty' / 'a hundred and ninety' (INC-2026-12-02-01)."""
    cur, last = 0, None
    for w in words:
        if w == "a" and last is None:
            cur, last = 1, "ones"
        elif w in ONES:
            v = ONES[w]
            below = cur % 100
            if not (below == 0 and last in (None, "hundred", "and")) and not (last == "tens" and v < 10):
                return None
            cur, last = cur + v, "ones" if v < 10 else "teen"
        elif w in TENS:
            if cur % 100 or last not in (None, "hundred", "and"):
                return None
            cur, last = cur + TENS[w], "tens"
        elif w == "hundred":
            if last not in (None, "ones") or cur >= 10:
                return None
            cur, last = max(cur, 1) * 100, "hundred"
        elif w == "and" and last == "hundred":
            last = "and"
        else:
            return None
    return cur if last not in (None, "and") else None


def _fmt(v: float) -> str:
    return str(int(v)) if v == int(v) else f"{v:g}"


def numbers_to_digits(text: str) -> str:
    def sub(m):
        words = [w.lower() for w in re.split(r"[\s-]+", m.group(1).strip())]
        unit, tail = m.group(2), m.group(3)
        for k in range(len(words)):                    # the longest suffix that is one number ("climb to four")
            ws = words[k:]
            if ws and ws[0] == "and":
                continue
            v = _value(ws + (["and", "a", "half"] if tail else []))
            if v is not None:
                head = m.group(1)[:_offset(m.group(1), k)]
                if tail and not unit.lower().endswith("s") and unit.lower() not in ("m", "cm", "mm"):
                    unit += "s"
                return f"{head}{_fmt(v)} {unit}"
        return m.group(0)
    return SPAN_RE.sub(sub, text)


def _offset(s: str, k: int) -> int:
    """Character offset of the k-th word in s."""
    if k == 0:
        return 0
    return [m.start() for m in re.finditer(r"[^\s-]+", s)][k]


# ---------------------------------------------------------------- flag brain_unit_guard (INC-2026-12-02-01)
NUMWORD = r"(?:" + "|".join(sorted(list(ONES) + list(TENS) + ["hundred"], key=len, reverse=True)) + r")"
UNREADABLE = [
    ("a unit I don't use (feet, inches, yards)",
     re.compile(r"(?:\d+(?:\.\d+)?|\b" + NUMWORD + r"|\ba|\ban|\bhalf)\s*(?:-\s*)?(?:feet|foot|ft|inch(?:es)?|yards?|yds?)\b", re.I)),
    ("a fraction", re.compile(r"\b(?:quarters?|thirds?|fifths?|sixths?|eighths?|tenths?)\b[^.?!]{0,20}?\b" + UNIT + r"\b|"
                              r"\b" + UNIT + r"\b[^.?!]{0,20}?\b(?:quarters?|thirds?|fifths?|sixths?|eighths?|tenths?)\b|"
                              r"\b\d+\s*/\s*\d+\b[^.?!]{0,20}?\b" + UNIT + r"\b", re.I)),
    ("a number I could only partly read",
     re.compile(r"\b" + NUMWORD + r"\b(?:[\s-]+(?:and|ish|or so|odd|\w*ish))*[\s-]+(?:\d|" + UNIT + r"\b)|"
                r"\b" + NUMWORD + r"-\w+\s+" + UNIT + r"\b", re.I)),
]


def unclear_length(text: str) -> str | None:
    """After numbers_to_digits: why a length in the words cannot be read for sure, or None."""
    for why, rx in UNREADABLE:
        if rx.search(text):
            return why
    return None


# ---------------------------------------------------------------- flag brain_number_strict (INC-2026-12-02-12)
MM_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(?:mm|millimet(?:re|er)s?)\b", re.I)
KNOWN_UNIT = r"(?:m|metres?|meters?|cm|centimet(?:re|er)s?)"
ANY_UNIT = (r"(?:m|metres?|meters?|cm|centimet(?:re|er)s?|mm|millimet(?:re|er)s?|feet|foot|ft|inch(?:es)?|yards?|yds?|"
            r"kilomet(?:re|er)s?|km)")
CLEAN_RE = re.compile(r"(?<![\w.])\d+(?:\.\d+)?\s*" + KNOWN_UNIT + r"\b", re.I)
VAGUE_AFTER_RE = re.compile(KNOWN_UNIT + r"\b\s*(?:and a (?:bit|little|half-?ish|tad|smidge)|or so|or more|or less|"
                            r"-?ish\b|plus\b|odd\b|and change|and something|give or take|at least|at most)", re.I)
VAGUE_BEFORE_RE = re.compile(r"\b(?:a few|few|a couple(?: of)?|couple of|some|several|many|a bunch of|a little|"
                             r"\w+-ish|\d+-ish|\d+\s*or\s*\d+|\d+\s*-\s*\d+|\d+\s*to\s*\d+)\s+(?:more\s+)?" + ANY_UNIT + r"\b",
                             re.I)
HEIGHT_CTX_RE = re.compile(r"\b(?:take ?off|lift ?off|hover|go up|fly up|climb|rise|ascend|altitude|height|high|up|pop up)\b",
                           re.I)
NO_UNIT_RE = re.compile(r"\b(?:to|at|of|up|by)\s+(\d+(?:\.\d+)?)(?![\d.])(?!\s*(?:%|percent|" + ANY_UNIT + r"\b|o'?clock|st\b|nd\b|"
                        r"rd\b|th\b|seconds?|secs?|minutes?|mins?|times?|degrees?))", re.I)


def mm_to_cm(text: str) -> str:
    """'120 millimetres' -> '12 cm' (the altitude parsers read m and cm only)."""
    return MM_RE.sub(lambda m: f"{float(m.group(1)) / 10:g} cm", text)


def strict_length_problem(text: str) -> str | None:
    """After numbers_to_digits + mm_to_cm: why the lengths in the words cannot be read for sure, or None. Every unit
    must be a clean '<digits> <m | cm>' with nothing vague after it; a height request must carry a unit."""
    why = unclear_length(text)
    if why:
        return why
    if VAGUE_BEFORE_RE.search(text) or VAGUE_AFTER_RE.search(text):
        return "a vague amount"
    clean = {m.end() for m in CLEAN_RE.finditer(text)}
    for m in re.finditer(r"(?<![\w.])" + ANY_UNIT + r"\b", text, re.I):
        if not any(e == m.end() for e in clean):
            before = text[:m.start()].rstrip()
            if re.search(r"(?:\d|\b(?:a|an|one|half|few|couple|some|several|of)\b)$", before, re.I) or not before:
                return "a length I could not read"
    if HEIGHT_CTX_RE.search(text) and NO_UNIT_RE.search(text):
        return "a number without a unit"
    return None


# ---------------------------------------------------------------- flag brain_number_no_unit_words (INC-2026-12-02-21)
NO_UNIT_WORDS_RE = re.compile(r"\b(?:to|at|of|up|by)\s+" + NUMWORD + r"(?:[\s-]+(?:point|and|" + NUMWORD + r"))*\b"
                              r"(?![\s-]+(?:point|and|" + NUMWORD + r")\b)"          # the whole number, no backtracking
                              r"(?!\s*(?:-\s*)?" + ANY_UNIT + r"\b)(?!\s*(?:%|per ?cent\b|of\b|more\b|another\b|side\b|thing\b|o'?clock\b|"
                              r"seconds?\b|minutes?\b|degrees?\b|times?\b))", re.I)


def no_unit_words_problem(text: str) -> str | None:
    """After numbers_to_digits: a worded number with no unit in a height request ('climb to two point one')."""
    if HEIGHT_CTX_RE.search(text) and NO_UNIT_WORDS_RE.search(text):
        return "a number without a unit"
    return None
