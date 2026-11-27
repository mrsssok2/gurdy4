"""Repo rules that can be checked offline."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def test_every_flag_defaults_off():
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert flags and not any(flags.values())


def test_packages_present():
    for p in ("gurdy4_description", "gurdy4_flight", "gurdy4_walk", "gurdy4_modes", "gurdy4_bringup"):
        assert (ROOT / "ros2_ws/src" / p / "package.xml").exists(), p

