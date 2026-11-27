#!/usr/bin/env python3
"""Thrust-to-weight + hover-time sanity check from robot.yaml (seconds, no ROS / Gazebo).

Prints T/W (empty, with the design payload, with the 100 g limit, and with a sagged battery), hover power and hover
minutes, and FLAGS every number that is only an estimate (`src: estimate` entries, and lines whose comment says
"estimate"), so nobody mistakes them for measurements. Exit 1 if a hard target fails:
T/W >= 2.0 with the payload limit, hover >= 5 min with the payload (80 % usable battery).

    ~/projects/.venv-gurdy3/bin/python scripts/tw_sanity.py [--robot-yaml PATH]
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gurdy4_core.robot import G, ROBOT_YAML, budget, hover_power_w, load_robot, total_mass  # noqa: E402

TW_MIN, HOVER_MIN = 2.0, 5.0


def estimates(cfg: dict, text: str) -> list[str]:
    out = []

    def walk(node, path):
        if isinstance(node, dict):
            if node.get("src") == "estimate":
                out.append(f"{path}: {node.get('mass', '')} {node.get('note', '')}".strip())
            for k, v in node.items():
                walk(v, f"{path}.{k}" if path else k)
    walk(cfg, "")
    stack = []                                  # yaml key path from indentation, for inline "# ... estimate" comments
    for line in text.splitlines():
        m = re.match(r"^(\s*)([A-Za-z0-9_]+):", line)
        if not m:
            continue
        ind = len(m.group(1))
        stack = [(i, k) for i, k in stack if i < ind] + [(ind, m.group(2))]
        if "#" in line and re.search(r"\bestimate", line.split("#", 1)[1], re.I) and "src:" not in line:
            out.append(f"{'.'.join(k for _, k in stack)}: {line.split('#', 1)[1].strip()}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot-yaml", default=str(ROBOT_YAML))
    a = ap.parse_args(argv)
    cfg = load_robot(a.robot_yaml)
    b = budget(cfg)
    r, pw = cfg["rotors"], cfg["power"]
    tmax = r["count"] * r["max_thrust_n"]
    m = total_mass(cfg)
    lim = cfg["payload"]["limit_kg"]
    e_wh = pw["battery_wh"] * pw["usable_fraction"]

    def hover(mass):
        w = hover_power_w(mass * G, cfg) + pw["avionics_w"]
        return w, 60.0 * e_wh / w

    sag = 20.3 / 24.0                           # loaded pack at 15 % (offline model, docs/flight_control.md): thrust ~ V^2
    rows = [("empty", m), (f"design payload {b.payload_kg * 1000:.0f} g", m + b.payload_kg),
            (f"payload limit {lim * 1000:.0f} g", m + lim)]
    print(f"robot.yaml: {a.robot_yaml}")
    print(f"mass {m * 1000:.0f} g, max thrust {tmax:.1f} N ({r['count']} x {r['max_thrust_n']:.2f} N)\n")
    print(f"| case | mass g | T/W | T/W at 15 % battery (est.) | hover W | hover min (80 % usable) |")
    print("|---|---|---|---|---|---|")
    fails = []
    for name, mass in rows:
        tw = tmax / (mass * G)
        w, mins = hover(mass)
        print(f"| {name} | {mass * 1000:.0f} | {tw:.2f} | {tw * sag ** 2:.2f} | {w:.0f} | {mins:.1f} |")
        if name.startswith("payload limit"):
            if tw < TW_MIN:
                fails.append(f"T/W {tw:.2f} < {TW_MIN} with {lim * 1000:.0f} g")
            if mins < HOVER_MIN:
                fails.append(f"hover {mins:.1f} min < {HOVER_MIN} min with {lim * 1000:.0f} g")
    print(f"\nhover throttle with payload: {b.hover_throttle_payload * 100:.0f} % of max thrust")
    est = estimates(cfg, Path(a.robot_yaml).read_text())
    print(f"\nESTIMATES ({len(est)}; not measured, weigh / test before trusting the numbers above):")
    for e in est:
        print(f"  [estimate] {e}")
    print("\nresult:", "FAIL: " + "; ".join(fails) if fails else f"PASS (T/W >= {TW_MIN}, hover >= {HOVER_MIN} min with the limit payload)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
