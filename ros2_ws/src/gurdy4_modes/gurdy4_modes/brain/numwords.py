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
    total, cur, seen = 0, 0, False
    for w in words:
        if w in ONES:
            if cur % 10 or (cur and ONES[w] >= 10):
                return None
            cur += ONES[w]
        elif w in TENS:
            if cur:
                return None
            cur += TENS[w]
        elif w == "hundred":
            cur = max(cur, 1) * 100
        elif w == "and" and seen:
            continue
        elif w == "a" and not seen:
            cur = 1
        else:
            return None
        seen = True
    return total + cur if seen else None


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
