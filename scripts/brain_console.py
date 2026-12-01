#!/usr/bin/env python3
"""Type commands to the brain (router + flight agent + the unchanged Gurdy 3.0 agent) on the fake robot. CPU only,
keyword parsing, text only. Details and ':' commands: ros2_ws/src/gurdy4_modes/gurdy4_modes/brain/console.py

    .venv/bin/python scripts/brain_console.py                       # interactive (type, Enter; :help, :quit)
    .venv/bin/python scripts/brain_console.py --flags brain_state_rules_first --battery 35
    printf 'take off\\nyes\\n:wait 12\\ncut the motors\\n:quit\\n' | .venv/bin/python scripts/brain_console.py   # a scripted take
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))
from gurdy4_modes.brain.console import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
