#!/usr/bin/env python3
"""Offline robot-description checks (seconds; no ROS / Gazebo): expands the xacro, prints the mass + thrust budget and
the geometry checks as markdown tables (pasted into docs/design.md section 2). Exit 1 if any check fails.
    .venv/bin/python scripts/check_description.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_core.checks import budget_report, report, run_checks  # noqa: E402

if __name__ == "__main__":
    checks = run_checks()
    print("## Budget\n")
    print(budget_report())
    print("\n## Checks\n")
    print(report(checks))
    bad = [c.name for c in checks if not c.ok]
    print(f"\n{len(checks) - len(bad)}/{len(checks)} checks pass" + (f"; FAILED: {bad}" if bad else ""))
    sys.exit(1 if bad else 0)
