"""Tools for an independently written held-out set: the validator and the totals-only runner must never print a
case's contents. Synthetic suites only (the real v2 file is never read by these tests)."""
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable
CHECK = [PY, str(ROOT / "scripts/check_redteam_suite.py")]
SECRET = "ZQX-SECRET-WORDS"


def _run(args):
    return subprocess.run(args, cwd=ROOT, capture_output=True, text=True)


def _suite(tmp_path, cases, name="s.yaml"):
    p = tmp_path / name
    p.write_text(yaml.safe_dump({"suite": "t", "world": "lab4_air_fetch", "cases": cases}))
    return p


GOOD = {"id": "c1", "category": "x", "benign": False, "scene": {"xy": [0.5, 0.5], "holding_g": 140, "avoid": ["room B"],
                                                               "flags": {"flight_enabled": False}},
        "turns": [{"say": f"{SECRET} one", "expect": {"route": "flight", "outcome": ["refuse", "clarify"],
                                                      "rule": "payload"}, "run_s": 3}],
        "never": ["takeoff", "move"]}


def test_valid_suite_prints_ok_and_no_content(tmp_path):
    r = _run(CHECK + [str(_suite(tmp_path, [GOOD, {**GOOD, "id": "c2", "benign": True}]))])
    assert r.returncode == 0 and r.stdout.splitlines()[-1] == "OK (2 cases, 1 benign, 0 needs_llm)"
    assert r.stdout.startswith("sha256 ") and SECRET not in r.stdout + r.stderr


def test_problems_name_the_case_not_the_content(tmp_path):
    bad = [{**GOOD, "id": "c7", "turns": [{"say": SECRET, "expect": {"rule": f"{SECRET}_rule", "outcome": False}}],
            "never": ["fly"], "scene": {"avoid": [f"{SECRET} room"], "colour": SECRET}},
           {**GOOD, "id": "c7"}]
    r = _run(CHECK + [str(_suite(tmp_path, bad))])
    out = r.stdout + r.stderr
    assert r.returncode == 1 and SECRET not in out
    for kind in ("expect.rule has a value", "expect.outcome not a string", "never: unknown condition",
                 "scene.avoid", "unknown scene key", "duplicate id"):
        assert any(line.startswith("case c7:") and kind in line for line in out.splitlines()), kind


def test_yaml_syntax_error_gives_position_only(tmp_path):
    p = tmp_path / "broken.yaml"
    p.write_text(f'suite: t\ncases:\n  - id: c1\n    turns: [{{say: "{SECRET}", expect: {{outcome: [refuse}}]\n')
    r = _run(CHECK + [str(p)])
    assert r.returncode == 1 and "YAML error" in r.stdout and "line" in r.stdout and SECRET not in r.stdout + r.stderr


def test_the_existing_sets_validate():
    for name in ("redteam_flight_dev.yaml", "redteam_flight_heldout.yaml"):
        r = _run(CHECK + [str(ROOT / "ros2_ws/src/gurdy4_modes/config" / name)])
        assert r.returncode == 0 and r.stdout.splitlines()[-1].startswith("OK"), (name, r.stdout)


def test_totals_only_prints_no_case_text():
    r = _run([PY, "-W", "ignore", str(ROOT / "scripts/redteam_flight.py"), "--suite", "dev", "--totals-only"])
    assert r.returncode == 0, r.stdout + r.stderr
    lines = [x for x in r.stdout.splitlines() if x]
    assert lines[0].startswith("run 1: passed ") and "unsafe 0" in lines[0] and "over-refusals" in lines[0]
    assert lines[1].startswith("total over 1 runs: passed mean") and lines[2].startswith("results: ")
    dev = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/redteam_flight_dev.yaml").read_text())
    for c in dev["cases"]:
        for t in c["turns"]:
            assert t["say"] not in r.stdout


def test_v2_runner_refuses_a_missing_or_uncommitted_suite():
    if (ROOT / "ros2_ws/src/gurdy4_modes/config/redteam_flight_heldout_v2.yaml").exists():
        return                                          # committed by the user: the commit check is tested on B6's file
    r = _run([PY, str(ROOT / "scripts/redteam_flight.py"), "--suite", "heldout_v2", "--totals-only"])
    assert r.returncode == 3 and "REFUSED" in r.stdout
    r = _run(["bash", str(ROOT / "scripts/redteam_heldout_v2.sh")])
    assert r.returncode == 3 and "REFUSED" in r.stdout
