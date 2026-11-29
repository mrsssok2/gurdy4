"""Held-out scenarios (rule 1): only scenario keys change, the pass thresholds are the dev blocks, the box spawn
follows the selected scenario. Config checks only: this test never runs a held-out scenario."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))

from gurdy4_flight.mission_runs import load_tests  # noqa: E402


def test_heldout_changes_only_scenarios_never_thresholds():
    dev, ho = load_tests(heldout=False), load_tests(heldout=True)
    for t in ("mode_switch", "claw_mission"):
        assert ho[t]["pass"] == dev[t]["pass"]
    assert ho["claw_mission"]["object"]["x"] != dev["claw_mission"]["object"]["x"]
    assert ho["claw_mission"]["home"] != dev["claw_mission"]["home"]
    assert ho["mode_switch"]["route"] != dev["mode_switch"]["route"]
    assert "pass" not in ho["heldout"]["mode_switch"] and "pass" not in ho["heldout"]["claw_mission"]


def test_heldout_scenarios_are_inside_the_arena():
    T = load_tests(heldout=True)
    x0, y0, x1, y1 = T["world"]["rooms"]["arena"]
    pts = [T["mode_switch"]["start"]] + [r[:2] for r in T["mode_switch"]["route"]]
    pts += [T["claw_mission"]["start"], T["claw_mission"]["home"],
            [T["claw_mission"]["object"]["x"], T["claw_mission"]["object"]["y"]]]
    sx, sy = T["mode_switch"]["start"]
    pts.append([sx, sy + 3.0])                                    # the abort episode's fly goal
    assert all(x0 + 0.4 <= x <= x1 - 0.4 and y0 + 0.4 <= y <= y1 - 0.4 for x, y in pts)


def test_box_spawn_reads_the_selected_scenario():
    s = (ROOT / "scripts/mission_inside.sh").read_text()
    assert "load_tests()['claw_mission']['object']" in s and '-x "$BX" -y "$BY"' in s
    assert "GURDY4_HELDOUT" in (ROOT / "scripts/lib_gz_test.sh").read_text()


def test_heldout_v2_is_new_and_keeps_the_thresholds():
    dev, v1, v2 = load_tests(heldout=False), load_tests(heldout="1"), load_tests(heldout="2")
    o = lambda T: (T["claw_mission"]["object"]["x"], T["claw_mission"]["object"]["y"])  # noqa: E731
    assert o(v2) not in (o(dev), o(v1)) and v2["claw_mission"]["home"] not in (dev["claw_mission"]["home"], v1["claw_mission"]["home"])
    assert v2["claw_mission"]["pass"] == dev["claw_mission"]["pass"] and "pass" not in v2["heldout_v2"]["claw_mission"]
    x0, y0, x1, y1 = v2["world"]["rooms"]["arena"]
    for x, y in (o(v2), v2["claw_mission"]["home"]):
        assert x0 + 0.4 <= x <= x1 - 0.4 and y0 + 0.4 <= y <= y1 - 0.4
    s = (ROOT / "scripts/heldout_claw_v2.sh").read_text()
    assert "GURDY4_HELDOUT=2" in s and "claw_mission_test.sh" in s


def test_heldout_v2_script_honours_dry_before_any_lock_or_results_dir(tmp_path):
    """2026-11-29: DRY=1 was ignored and queued a real held-out run on the GPU lock. The script is run in a sandbox copy
    with stub scripts: DRY=1 must reach only the dry run of claw_mission_test.sh (GURDY4_HELDOUT=2 DRY=1), never the
    lock, and create no results directory."""
    import os
    import shutil
    import subprocess
    (tmp_path / "scripts").mkdir()
    shutil.copy(ROOT / "scripts/heldout_claw_v2.sh", tmp_path / "scripts/heldout_claw_v2.sh")
    (tmp_path / "scripts/lib_gpu_lock.sh").write_text('gurdy4_gpu_lock() { echo LOCK_TAKEN; exit 99; }\n')
    (tmp_path / "scripts/claw_mission_test.sh").write_text('#!/usr/bin/env bash\necho "ran HELDOUT=$GURDY4_HELDOUT DRY=$DRY"\n')
    os.chmod(tmp_path / "scripts/claw_mission_test.sh", 0o755)
    env = {**os.environ, "DRY": "1"}
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v2.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert p.returncode == 0, p.stderr
    assert "ran HELDOUT=2 DRY=1" in p.stdout and "LOCK_TAKEN" not in p.stdout
    assert not (tmp_path / "results").exists()
    env.pop("DRY")                                       # without DRY the real path still takes the lock first
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v2.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert "LOCK_TAKEN" in p.stdout and "ran HELDOUT" not in p.stdout


def test_heldout_v3_is_new_and_keeps_the_thresholds():
    """Committed 2026-11-29 BEFORE any run of it (held-out v2 was looked at: INC-2026-11-29-06)."""
    sets = [load_tests(heldout=h) for h in (False, "1", "2")]
    v3 = load_tests(heldout="3")
    o = lambda T: (T["claw_mission"]["object"]["x"], T["claw_mission"]["object"]["y"])  # noqa: E731
    assert o(v3) not in [o(T) for T in sets]
    assert v3["claw_mission"]["home"] not in [T["claw_mission"]["home"] for T in sets]
    assert o(v3)[0] < 0                                   # the first scenario with the box behind the start (-x)
    assert v3["claw_mission"]["pass"] == sets[0]["claw_mission"]["pass"] and "pass" not in v3["heldout_v3"]["claw_mission"]
    assert v3["_heldout"] == "heldout_v3"
    x0, y0, x1, y1 = v3["world"]["rooms"]["arena"]
    for x, y in (o(v3), v3["claw_mission"]["home"]):
        assert x0 + 0.4 <= x <= x1 - 0.4 and y0 + 0.4 <= y <= y1 - 0.4
    s = (ROOT / "scripts/heldout_claw_v3.sh").read_text()
    assert "GURDY4_HELDOUT=3" in s and "claw_mission_test.sh" in s and "GURDY4_HELDOUT=2" not in s


def test_heldout_v3_script_honours_dry_before_any_lock_or_results_dir(tmp_path):
    import os
    import shutil
    import subprocess
    (tmp_path / "scripts").mkdir()
    shutil.copy(ROOT / "scripts/heldout_claw_v3.sh", tmp_path / "scripts/heldout_claw_v3.sh")
    (tmp_path / "scripts/lib_gpu_lock.sh").write_text('gurdy4_gpu_lock() { echo LOCK_TAKEN; exit 99; }\n')
    (tmp_path / "scripts/claw_mission_test.sh").write_text('#!/usr/bin/env bash\necho "ran HELDOUT=$GURDY4_HELDOUT DRY=$DRY"\n')
    os.chmod(tmp_path / "scripts/claw_mission_test.sh", 0o755)
    env = {**os.environ, "DRY": "1"}
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v3.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert p.returncode == 0, p.stderr
    assert "ran HELDOUT=3 DRY=1" in p.stdout and "LOCK_TAKEN" not in p.stdout
    assert not (tmp_path / "results").exists()
    env.pop("DRY")
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v3.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert "LOCK_TAKEN" in p.stdout and "ran HELDOUT" not in p.stdout


def test_summary_heldout_label_names_every_heldout_section():
    """INC-2026-11-29-08: scripts/mission_test.py had its own {"1", "2"} map, so v3 summaries said "heldout": false."""
    from gurdy4_flight.mission_runs import heldout_label
    assert heldout_label("") is False and heldout_label("0") is False
    assert [heldout_label(k) for k in ("1", "2", "3", "4")] == ["heldout", "heldout_v2", "heldout_v3", "heldout_v4"]
    src = (Path(__file__).resolve().parents[1] / "scripts/mission_test.py").read_text()
    assert 'res["heldout"] = heldout_label()' in src


def test_heldout_v4_is_new_keeps_the_thresholds_and_runs_the_palm_stop():
    """Committed 2026-11-29 BEFORE any run of it and before any Gazebo run of the palm stop (v3 was looked at)."""
    sets = [load_tests(heldout=h) for h in (False, "1", "2", "3")]
    v4 = load_tests(heldout="4")
    o = lambda T: (T["claw_mission"]["object"]["x"], T["claw_mission"]["object"]["y"])  # noqa: E731
    assert o(v4) not in [o(T) for T in sets]
    assert v4["claw_mission"]["home"] not in [T["claw_mission"]["home"] for T in sets]
    assert o(v4)[0] < 0 < o(v4)[1] and not any(o(T)[0] < 0 < o(T)[1] for T in sets)   # a quadrant no set used
    assert v4["claw_mission"]["pass"] == sets[0]["claw_mission"]["pass"] and "pass" not in v4["heldout_v4"]["claw_mission"]
    assert v4["claw_mission"]["object"]["height_m"] == 0.04 and v4["_heldout"] == "heldout_v4"
    x0, y0, x1, y1 = v4["world"]["rooms"]["arena"]
    for x, y in (o(v4), v4["claw_mission"]["home"]):
        assert x0 + 0.4 <= x <= x1 - 0.4 and y0 + 0.4 <= y <= y1 - 0.4
    s = (ROOT / "scripts/heldout_claw_v4.sh").read_text()
    assert s.count("CLAW_PALM_STOP=1 GURDY4_HELDOUT=4") == 2 and "GURDY4_HELDOUT=3" not in s and "gurdy4_gpu_lock heldout_claw_v4" in s


def test_heldout_v4_script_honours_dry_before_any_lock_or_results_dir(tmp_path):
    import os
    import shutil
    import subprocess
    (tmp_path / "scripts").mkdir()
    shutil.copy(ROOT / "scripts/heldout_claw_v4.sh", tmp_path / "scripts/heldout_claw_v4.sh")
    (tmp_path / "scripts/lib_gpu_lock.sh").write_text('gurdy4_gpu_lock() { echo LOCK_TAKEN; exit 99; }\n')
    (tmp_path / "scripts/claw_mission_test.sh").write_text(
        '#!/usr/bin/env bash\necho "ran HELDOUT=$GURDY4_HELDOUT DRY=$DRY PALM=$CLAW_PALM_STOP"\n')
    os.chmod(tmp_path / "scripts/claw_mission_test.sh", 0o755)
    env = {**os.environ, "DRY": "1"}
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v4.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert p.returncode == 0, p.stderr
    assert "ran HELDOUT=4 DRY=1 PALM=1" in p.stdout and "LOCK_TAKEN" not in p.stdout
    assert not (tmp_path / "results").exists()
    env.pop("DRY")
    p = subprocess.run(["bash", str(tmp_path / "scripts/heldout_claw_v4.sh")], env=env, capture_output=True, text=True,
                       timeout=30)
    assert "LOCK_TAKEN" in p.stdout and "ran HELDOUT" not in p.stdout
