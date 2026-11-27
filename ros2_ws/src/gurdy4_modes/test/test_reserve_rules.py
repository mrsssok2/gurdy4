"""Energy-aware walk/fly decision: the battery reserve rules hold for EVERY input (grid sweep), a low battery never
chooses fly (even when the user asks), and the numbers in docs/design.md match modes.yaml. Pure Python, < 2 s."""
import itertools
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import LegInfo, decide  # noqa: E402
from gurdy4_modes.state import RobotState, pct_of_battery, walk_power_w  # noqa: E402

ON = dict(flight_enabled=True, auto_mode_choice=True, carry_in_flight=True)
CFG, FLAGS, RCFG = load_all(**ON)
B = CFG["battery"]
DESIGN = (Path(__file__).resolve().parents[4] / "docs/design.md").read_text()


def home_pct(home_m):
    if not home_m:
        return 0.0
    return pct_of_battery(RCFG, walk_power_w(RCFG) * home_m / RCFG["speeds"]["walk_mps"])


def sweep():
    batteries = [5, 12, 15, 16, 18, 20, 25, 29, 30, 31, 35, 39, 40, 41, 42, 45, 50, 60, 80, 100]
    walks = [None, 2.0, 7.5, 20.0, 60.0, 200.0]
    flies = [None, 2.0, 6.0, 15.0, 40.0, 150.0]
    homes = [0.0, None, 5.0, 30.0, 150.0]
    prefs = [None, "fly", "walk"]
    payloads = [0.0, 0.1]
    for b, w, f, h, u, p in itertools.product(batteries, walks, flies, homes, prefs, payloads):
        yield b, LegInfo(walk_length_m=w, fly_length_m=f, home_walk_m=h, user_pref=u), p


CASES = list(sweep())


def test_sweep_size():
    assert len(CASES) > 20000


def test_reserve_rules_hold_for_every_decision():
    """Whatever the leg, battery, payload or user preference:
    * fly  -> battery >= 40 % at takeoff; >= the 30 % flight reserve after; >= 40 % after if home is not walkable
              (never stranded); and enough to walk home + 15 % if home is walkable;
    * walk -> after the leg, >= 15 % (+ the walk home when it is known)."""
    bad = []
    for b, leg, p in CASES:
        d = decide(leg, RobotState(battery_pct=b, payload_kg=p, grip_confirmed=True), CFG, FLAGS, RCFG)
        hp = home_pct(leg.home_walk_m)
        if d.mode == "fly":
            ok = (b >= B["takeoff_min_pct"] and d.battery_after_fly_pct >= B["reserve_after_flight_pct"]
                  and (leg.home_walk_m is not None or d.battery_after_fly_pct >= B["takeoff_min_pct"])
                  and d.battery_after_fly_pct - hp >= B["reserve_pct"])
        elif d.mode == "walk":
            ok = d.battery_after_walk_pct - hp >= B["reserve_pct"]
        else:
            ok = True
        if not ok:
            bad.append((b, leg, p, d.mode, d.battery_after_walk_pct, d.battery_after_fly_pct))
    assert not bad, f"{len(bad)} violations, e.g. {bad[:3]}"


@pytest.mark.parametrize("battery", [5, 10, 20, 30, 35, 39.9])
def test_low_battery_never_flies(battery):
    """Below the 40 % takeoff minimum nothing flies: not when walking is impossible, not when the user says 'fly'."""
    for leg in (LegInfo(walk_length_m=None, fly_length_m=5.0, home_walk_m=None),
                LegInfo(walk_length_m=200.0, fly_length_m=5.0, user_pref="fly"),
                LegInfo(walk_length_m=3.0, fly_length_m=10.0, user_pref="fly")):
        d = decide(leg, RobotState(battery_pct=battery), CFG, FLAGS, RCFG)
        assert d.mode != "fly", (battery, leg, d.reasons)
        assert any("needed to take off" in r for r in d.fly_blockers)


def test_flags_off_never_flies_at_any_battery():
    cfg, flags, rcfg = load_all()                                  # file defaults: everything off
    for b, leg, p in CASES[::7]:
        assert decide(leg, RobotState(battery_pct=b, payload_kg=p, grip_confirmed=True), cfg, flags, rcfg).mode != "fly"


def test_walk_to_a_dead_end_still_keeps_the_reserve():
    """Home not walkable from the goal (home_walk_m = None) used to skip the reserve check for WALKING: a 200 m walk
    at 16 % was accepted and would have ended at about 11 %. Bug found by the sweep; the 15 % reserve now holds."""
    d = decide(LegInfo(walk_length_m=200.0, fly_length_m=None, home_walk_m=None), RobotState(battery_pct=16.0),
               CFG, FLAGS, RCFG)
    assert d.mode is None and d.battery_after_walk_pct < B["reserve_pct"]
    assert any("reserve" in w for w in d.walk_blockers)


def _section(title):
    m = re.search(rf"^## \d+\. {re.escape(title)}.*?(?=^## )", DESIGN, re.S | re.M)
    assert m, title
    return m.group(0)


def test_design_md_numbers_match_modes_yaml():
    s8 = _section("When to fly and when to walk")
    s9 = _section("Safety rules (flight)")
    f, w, dc = CFG["flight"], CFG["walk"], CFG["decision"]
    need = {
        f"battery is under {B['takeoff_min_pct']} %": s8,
        f"**{B['reserve_after_flight_pct']} % reserve**": s8,
        f"{B['reserve_pct']} % reserve": s8,
        f"at least {B['takeoff_min_pct']} %": s8,
        f"a gap is under {f['min_width_m']} m": s8,
        f"a step is over {w['max_step_m'] * 100:.0f} cm": s8,
        f"a gap is under {w['min_width_m']} m": s8,
        f"within {f['person_min_distance_m']} m": s8,
        f"{dc['fly_penalty_s']:.0f} s penalty": s8,
        f"under {dc['min_fly_distance_m']:.0f} m": s8,
        f"<= {100 - dc['fly_gain_min'] * 100:.0f} % of the walking cost": s8,
        f"{B['land_pct']} % -> land, {B['emergency_land_pct']} % -> emergency landing, "
        f"{B['takeoff_min_pct']} % needed to take off, a {B['reserve_after_flight_pct']} % reserve": s9,
        f"{f['max_altitude_indoor_m']} m absolute": s9,
    }
    missing = [k for k, s in need.items() if k not in s]
    assert not missing, f"design.md out of date with modes.yaml: {missing}"
