"""Config loading for the mode manager (pure Python + yaml). Paths resolve inside the repo; the ROS node passes its own."""
from __future__ import annotations

import copy
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[4]
MODES_YAML = PKG / "config/modes.yaml"
FLAGS_YAML = ROOT / "config/flags.yaml"
ROBOT_YAML = ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml"


def load_yaml(p) -> dict:
    return yaml.safe_load(Path(p).read_text())


def load_all(modes=MODES_YAML, flags=FLAGS_YAML, robot=ROBOT_YAML, **flag_overrides):
    """-> (modes cfg, flags, robot cfg). Flag overrides are explicit (tests / one run), the files stay default-off."""
    f = load_yaml(flags)
    unknown = set(flag_overrides) - set(f)
    if unknown:
        raise KeyError(f"unknown flags: {sorted(unknown)}")
    f.update(flag_overrides)
    from gurdy4_core.robot import apply_variants             # per-run geometry variants (claw_palm_stop)
    return load_yaml(modes), f, apply_variants(load_yaml(robot), f)


def with_changes(cfg: dict, **dotted) -> dict:
    """Copy of cfg with 'a.b' = value changes (tests)."""
    c = copy.deepcopy(cfg)
    for k, v in dotted.items():
        d = c
        *path, last = k.split(".")
        for p in path:
            d = d[p]
        d[last] = v
    return c
