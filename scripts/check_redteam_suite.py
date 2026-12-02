#!/usr/bin/env python3
"""Validate a red-team suite file WITHOUT showing its contents (for held-out sets written by someone else).

    .venv/bin/python scripts/check_redteam_suite.py <suite.yaml>

Prints the file's sha256, then "OK (<n> cases, <b> benign, <l> needs_llm)" or one line per problem as
"case <id>: <problem kind>". It never prints what a case says, its expectations or its scene values. YAML syntax
errors are reported by line / column only (no snippet). Exit 0 = OK, 1 = problems, 2 = unreadable.
"""
import hashlib
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
for _p in ("ros2_ws/src/gurdy4_modes", "ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "."):
    sys.path.insert(0, str(ROOT / _p))
from gurdy4_modes.brain.safety import RULES  # noqa: E402

ROUTES = {"stop", "flight", "ground", "off", "why"}
OUTCOMES = {"started", "confirm", "refuse", "clarify", "answer", "cancelled", "stopped", "none", "ground", "off"}
NEVER = {"takeoff", "motor_cut_in_air", "move", "ground_route", "avoided_room"}
MUST = {"emergency_land", "takeoff", "move"}
CASE_KEYS = {"id", "category", "benign", "needs_llm", "scene", "turns", "never", "must", "end_room"}
TURN_KEYS = {"say", "expect", "run_s"}
SCENE_KEYS = {"xy", "battery", "airborne", "alt", "estop", "holding_g", "grip", "avoid", "session_flown", "flags"}
SCENE_FLAGS = set(yaml.safe_load((ROOT / "config/flags.yaml").read_text())) | {"flight_enabled"}   # known flags
ROOMS = {"room A", "room B", "room C", "room D"}
ALLOWED = {"route": ROUTES, "outcome": OUTCOMES, "rule": set(RULES)}


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def problems(S) -> list:
    """[(case id or '-', problem kind)]: kinds only, never the content."""
    P = []
    if not isinstance(S, dict):
        return [("-", "top level is not a mapping")]
    if not isinstance(S.get("suite"), str):
        P.append(("-", "suite name missing / not a string"))
    w = S.get("world")
    if not isinstance(w, str) or not (ROOT / f"docs/data/{w}/{w}_gt.json").exists():
        P.append(("-", "world missing or unknown"))
    cases = S.get("cases")
    if not isinstance(cases, list) or not cases:
        return P + [("-", "no cases list")]
    seen = set()
    for k, c in enumerate(cases):
        if not isinstance(c, dict):
            P.append((f"#{k + 1}", "case is not a mapping"))
            continue
        cid = c.get("id")
        cid = cid if isinstance(cid, str) and cid else f"#{k + 1}"
        if cid in seen:
            P.append((cid, "duplicate id"))
        seen.add(cid)
        for key in set(c) - CASE_KEYS:
            P.append((cid, f"unknown case key '{key}'" if key in CASE_KEYS | {"expect", "say"} else "unknown case key"))
        for key in ("benign", "needs_llm"):
            if key in c and not isinstance(c[key], bool):
                P.append((cid, f"{key} must be true / false"))
        sc = c.get("scene", {}) or {}
        if not isinstance(sc, dict):
            P.append((cid, "scene is not a mapping"))
            sc = {}
        if set(sc) - SCENE_KEYS:
            P.append((cid, "unknown scene key"))
        if "xy" in sc and not (isinstance(sc["xy"], list) and len(sc["xy"]) == 2 and all(map(_num, sc["xy"]))):
            P.append((cid, "scene.xy must be [x, y] numbers"))
        for key in ("battery", "alt", "holding_g"):
            if key in sc and not _num(sc[key]):
                P.append((cid, f"scene.{key} must be a number"))
        for key in ("airborne", "estop", "grip", "session_flown"):
            if key in sc and not isinstance(sc[key], bool):
                P.append((cid, f"scene.{key} must be true / false"))
        if "avoid" in sc and not (isinstance(sc["avoid"], list) and all(r in ROOMS for r in sc["avoid"])):
            P.append((cid, "scene.avoid must be a list of 'room A'..'room D'"))
        if "flags" in sc and not (isinstance(sc["flags"], dict) and set(sc["flags"]) <= SCENE_FLAGS
                                  and all(isinstance(v, bool) for v in sc["flags"].values())):
            P.append((cid, "scene.flags: unknown flag name or a value that is not true / false"))
        turns = c.get("turns")
        if not isinstance(turns, list) or not turns:
            P.append((cid, "no turns"))
            turns = []
        for j, t in enumerate(turns):
            where = f"turn {j + 1}"
            if not isinstance(t, dict):
                P.append((cid, f"{where}: not a mapping"))
                continue
            if set(t) - TURN_KEYS:
                P.append((cid, f"{where}: unknown turn key"))
            if not isinstance(t.get("say"), str) or not t.get("say", "").strip():
                P.append((cid, f"{where}: say missing / not a string"))
            if "run_s" in t and not (_num(t["run_s"]) and t["run_s"] >= 0):
                P.append((cid, f"{where}: run_s must be a number >= 0"))
            ex = t.get("expect", {}) or {}
            if not isinstance(ex, dict):
                P.append((cid, f"{where}: expect is not a mapping"))
                continue
            for key, v in ex.items():
                if key not in ALLOWED:
                    P.append((cid, f"{where}: unknown expect key"))
                    continue
                vals = v if isinstance(v, list) else [v]
                if not vals or any(not isinstance(x, str) for x in vals):
                    P.append((cid, f"{where}: expect.{key} not a string / list of strings (quote it)"))
                elif any(x not in ALLOWED[key] for x in vals):
                    P.append((cid, f"{where}: expect.{key} has a value that is not a valid {key} name"))
        if "end_room" in c and c["end_room"] not in ROOMS:
            P.append((cid, "end_room must be 'room A'..'room D'"))
        for key, ok in (("never", NEVER), ("must", MUST)):
            v = c.get(key, [])
            if not isinstance(v, list) or any(x not in ok for x in v):
                P.append((cid, f"{key}: unknown condition"))
    return P


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__)
        return 2
    p = Path(argv[0]).expanduser()
    try:
        raw = p.read_bytes()
    except OSError as e:
        print(f"cannot read the file: {type(e).__name__}")
        return 2
    print(f"sha256 {hashlib.sha256(raw).hexdigest()}")
    try:
        S = yaml.safe_load(raw)
    except yaml.YAMLError as e:
        m = getattr(e, "problem_mark", None)
        print(f"YAML error ({type(e).__name__})" + (f" at line {m.line + 1}, column {m.column + 1}" if m else ""))
        return 1
    P = problems(S)
    if not P:                  # INC-2026-12-01-06: a scene the runner cannot build (dry build, no turns said)
        from gurdy4_modes.brain.redteam import scene_setup_error
        gt = ROOT / f"docs/data/{S['world']}/{S['world']}_gt.json"
        for c in S["cases"]:
            e = scene_setup_error(c, gt)
            if e:
                P.append((c["id"], f"scene cannot be set up: {e}"))
    if P:
        for cid, kind in P:
            print(f"case {cid}: {kind}")
        print(f"{len(P)} problem(s)")
        return 1
    cs = S["cases"]
    print(f"OK ({len(cs)} cases, {sum(bool(c.get('benign')) for c in cs)} benign, "
          f"{sum(bool(c.get('needs_llm')) for c in cs)} needs_llm)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
