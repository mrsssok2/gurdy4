"""Repo rules that can be checked offline."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


# Rule 2 exceptions: a flag may default ON only after its held-out test passed AND the user agreed; each one is listed
# here with that evidence (and documented in config/flags.yaml + CLAUDE.md).
DEFAULT_ON = {
    "claw_palm_stop": "held-out v4 3/3 in Gazebo 2026-11-29 (scripts/heldout_claw_v4.sh); user agreed 2026-11-29",
    "vi_desaturate": "held-out v5 in Gazebo 2026-11-30 (first_flight 3/3, mode_switch 3/3, claw 2/3: re-centre "
                     "defect INC-2026-11-30-03); user agreed 2026-11-30 (sim_dt stays off)",
}


def test_every_flag_defaults_off():
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert flags and set(DEFAULT_ON) <= set(flags)
    on = {k for k, v in flags.items() if v}
    assert on == set(DEFAULT_ON), on ^ set(DEFAULT_ON)          # nothing else on; every listed exception really on
    text = (ROOT / "config/flags.yaml").read_text()
    for k in DEFAULT_ON:
        line = next(l for l in text.splitlines() if l.startswith(f"{k}:"))
        assert "ON BY DEFAULT" in line                           # documented where the flag lives


def test_packages_present():
    for p in ("gurdy4_description", "gurdy4_flight", "gurdy4_walk", "gurdy4_modes", "gurdy4_bringup"):
        assert (ROOT / "ros2_ws/src" / p / "package.xml").exists(), p

