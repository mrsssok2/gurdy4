#!/usr/bin/env python3
"""Print the lab4_air walk/fly mission table (markdown): planner lengths, times, energies and the decision.
Offline, seconds. Flags: flight_enabled + auto_mode_choice on (carry_in_flight on for the return legs with an object).
    .venv/bin/python scripts/mission_table.py [--energy-weight S_PER_WH]   # override decision.energy_s_per_wh
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))

from gurdy4_modes.config import load_all, with_changes  # noqa: E402
from gurdy4_modes.decision import decide  # noqa: E402
from gurdy4_modes.state import RobotState  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402

GT = ROOT / "docs/data/lab4_air/lab4_air_gt.json"


def missions(w):
    o = {x["name"]: (x["x"], x["y"]) for x in w.gt["objects"]}
    g = {k: tuple(v) for k, v in w.gt["room_goals"].items()}
    return [
        ("bring me the can on the shelf (to the shelf)", (0, 0), o["can_shelf"], "can_shelf", 0.0, (), 100),
        ("... back with the 60 g can", o["can_shelf"], (0.6, 0.0), None, 0.060, (), 100),
        ("bring me the box on the table (to the table)", (0, 0), o["box_table"], "box_table", 0.0, (), 100),
        ("go to the toolbox past the trench", (0, 0), o["toolbox_trench"], "toolbox_trench", 0.0, (), 100),
        ("room B west -> red barrel (behind the clutter)", (3.3, 0.0), (2.8, 4.85), None, 0.0, (), 100),
        ("spawn -> red barrel", (0, 0), (2.8, 4.85), None, 0.0, (), 100),
        ("go to room B", (0, 0), g["room B"], None, 0.0, (), 100),
        ("go to room C", (0, 0), g["room C"], None, 0.0, (), 100),
        ("go to room D", (0, 0), g["room D"], None, 0.0, (), 100),
        ("go to room D at 45 % battery", (0, 0), g["room D"], None, 0.0, (), 45),
        ("toolbox past the trench at 45 % battery", (0, 0), o["toolbox_trench"], "toolbox_trench", 0.0, (), 45),
        ("go to room D at 16 % battery", (0, 0), g["room D"], None, 0.0, (), 16),
        ("bring me the can on the shelf at 44 % battery", (0, 0), o["can_shelf"], "can_shelf", 0.0, (), 44),
        ("go to room D, avoid room B", (0, 0), g["room D"], None, 0.0, ("room B",), 100),
    ]


def rows(energy_weight=None):
    cfg, flags, rcfg = load_all(flight_enabled=True, auto_mode_choice=True, carry_in_flight=True)
    if energy_weight is not None:
        cfg = with_changes(cfg, **{"decision.energy_s_per_wh": energy_weight})
    base = World3D.from_gt(GT, cfg, speeds=rcfg["speeds"])
    out = []
    for name, s, gpt, target, payload, avoid, batt in missions(base):
        w = base.with_avoid(set(avoid)) if avoid else base
        info, wp, fp = w.leg(s, gpt, target, home=(0.0, 0.0))
        d = decide(info, RobotState(battery_pct=batt, payload_kg=payload, grip_confirmed=True), cfg, flags, rcfg)
        out.append((name, info, wp, fp, d))
    return out


def fmt(x, nd=1, unit=""):
    return "—" if x is None else f"{x:.{nd}f}{unit}"


def table(energy_weight=None):
    lines = ["| mission | walk m / s / Wh | fly m / s / Wh (level) | decision | reason |", "|---|---|---|---|---|"]
    for name, info, wp, fp, d in rows(energy_weight):
        walk = f"{fmt(info.walk_length_m)} / {fmt(d.walk_s, 0)} / {fmt(d.walk_wh, 2)}" if info.walk_length_m else "none"
        fly = (f"{fmt(info.fly_length_m)} / {fmt(d.fly_s, 0)} / {fmt(d.fly_wh, 2)} ({fp.level} m)" if fp else
               ("none" if info.fly_length_m is None else "blocked"))
        lines.append(f"| {name} | {walk} | {fly} | **{d.mode or 'refused'}** | {'; '.join(d.reasons)} |")
    return "\n".join(lines)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--energy-weight", type=float, default=None)
    print(table(ap.parse_args().energy_weight))
