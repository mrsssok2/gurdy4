"""scripts/tw_sanity.py: passes on robot.yaml, flags estimates, fails a robot that cannot lift the payload."""
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import tw_sanity  # noqa: E402
from gurdy4_core.robot import ROBOT_YAML, budget, load_robot  # noqa: E402


def test_passes_and_numbers_match_the_budget(capsys):
    assert tw_sanity.main([]) == 0
    out = capsys.readouterr().out
    b = budget(load_robot())
    assert f"| {b.tw_payload:.2f} |" in out and f"| {b.flight_min_payload:.1f} |" in out
    assert "result: PASS" in out


def test_flags_every_estimate(capsys):
    tw_sanity.main([])
    out = capsys.readouterr().out
    cfg = load_robot()
    n_src = sum(1 for c in cfg["components"].values() if c.get("src") == "estimate")
    assert len(re.findall(r"\[estimate\] components\.", out)) == n_src
    assert "[estimate] rotors.moment_constant" in out


def test_fails_when_too_heavy(tmp_path, capsys):
    cfg = load_robot()
    cfg["components"]["battery"]["mass"] = 3.5                    # 4.6 kg: T/W 1.6 with 100 g
    p = tmp_path / "robot.yaml"
    p.write_text(yaml.safe_dump(cfg))
    assert tw_sanity.main(["--robot-yaml", str(p)]) == 1
    assert "FAIL: T/W" in capsys.readouterr().out
