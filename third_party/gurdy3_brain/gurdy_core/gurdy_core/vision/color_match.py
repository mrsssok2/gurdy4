"""Matching an asked colour ("the orange cone") against a semantic-map track. Pure Python (no numpy): used by the fetch session,
the ROS backend and the semantic map; colour NAMING of image crops is colors.py."""
from __future__ import annotations


# ---- matching an asked colour against a semantic-map track (2026-11-29, INC-20261129-05)
# The naming rule (colors._hue_name) calls a dark orange 'brown' (hue 15-40 deg, value < 0.6): orange mini cones in shade / at range were
# confirmed as BROWN tracks (retest_1129 mini_cone_3: 17 of 20 sightings brown, 3 orange) and 'pick up the orange mini cone' found nothing.
# Rule, checked by replaying every committed fetch sighting log against ground truth (vision/replay_color_match.py): a track whose
# winning colour is a ONE-WAY detector confusion of the asked colour (brown for orange; asking for 'brown' stays exact) matches only
# if it also has >= VOTES_MIN votes of the asked colour itself. A plain vote-share rule, a two-way orange<->brown rule and a
# confusion without own votes were all tried and REJECTED: they matched objects that do not exist ('orange mini toolbox' -> the
# yellow toolbox sometimes named brown; 'gray traffic cone' -> the white cones; 'brown mini cone' -> the orange cone). The confusion
# is also PER CLASS (only where it was verified in the logs): without that, 'orange mini toolbox' matched the orange cone that the
# detector had mis-classed as a brown mini toolbox (smoke_1128b/cube). Add a class here only with a replay that shows no new
# wrong-object match.
CONFUSIONS = {"mini_cone": {"orange": {"brown"}}}
# 3 -> 2 (2026-11-29): retest_1129b_r1 mini_cone_3 was confirmed with 17 brown / 2 orange votes and not found; replay of 52 logs:
# 2 (and 1) add no wrong match, 2 matches that cone at 410.7 s sim. 2 still needs more than a single orange reading.
VOTES_MIN = 2


def color_match(asked: str, color: str, counts: dict | None = None, cls: str | None = None) -> int:
    """2 = the track's colour IS the asked one; 1 = tolerant: for this class the track's colour is a one-way detector confusion of
    the asked colour AND the asked colour has >= VOTES_MIN of the track's own colour votes; 0 = no. No asked colour = 2."""
    if not asked:
        return 2
    a, c = asked.lower(), (color or "").lower()
    if a == c:
        return 2
    if c in CONFUSIONS.get(cls or "", {}).get(a, ()) and counts and counts.get(a, 0) >= VOTES_MIN:
        return 1
    return 0


def best_color_matches(asked: str, items, color_of, counts_of=lambda x: None, cls_of=lambda x: None):
    """Exact colour matches if there are any, else the tolerant ones (never mixes: an exactly-named object beats a confused one)."""
    scored = [(color_match(asked, color_of(x), counts_of(x), cls_of(x)), x) for x in items]
    top = max((s for s, _ in scored), default=0)
    return [x for s, x in scored if s == top and s > 0]
