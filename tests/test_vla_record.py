"""Belly-claw grasp VLA data (flag vla_grasp, off): recorder + export, pure parts (no LeRobot, no Gazebo)."""
import json
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gurdy4_core import vla_export as X  # noqa: E402
from gurdy4_core import vla_record as R  # noqa: E402


def test_flag_off():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["vla_grasp"] is False


def test_plan_is_seeded_bounded_and_never_a_heldout_seed():
    a, b = R.episode_plan(7), R.episode_plan(7)
    assert a == b and a != R.episode_plan(8)
    for s in range(200):
        p = R.episode_plan(s)
        assert (p["land_dx"] ** 2 + p["land_dy"] ** 2) ** 0.5 <= R.OFFSET_MAX + 1e-4 < 0.03     # inside the land-over check
        assert abs(p["box_yaw"]) <= R.YAW_MAX and R.BOX_AREA[0] <= p["box_x"] <= R.BOX_AREA[1]
    import pytest
    with pytest.raises(ValueError):
        R.episode_plan(R.SEED_MAX)


def test_rows_follow_sim_time():
    assert R.row_due(0.0, None, 10) and not R.row_due(0.05, 0.0, 10) and R.row_due(0.1, 0.0, 10)


def _episode(root, k, success=True, n=30, hz=10.0):
    w = R.EpisodeWriter(root, k, {"plan_seed": k, "record_hz": 10.0, "instruction": "pick up the box"},
                        encode=lambda rgb: b"png")
    for i in range(n):
        w.add(i / hz, [0.01, -0.02, 0.05, 0.09], [0.01, 0.0, 0.0, 1.0, 0.0], np.zeros((4, 4, 3), np.uint8))
    w.close({"outcome": "success" if success else "fail"})
    return w.dir


def test_writer_export_selection_and_frames(tmp_path):
    _episode(tmp_path, 1)
    _episode(tmp_path, 2, success=False)
    _episode(tmp_path, 3, n=5)
    _episode(tmp_path, 4, hz=5.0)                                     # rows not at record_hz in sim time
    rep = X.selection_report([tmp_path])
    assert rep["recorded"] == 4 and rep["selected"] == 1 and rep["rejected_short"] == 1 and rep["rejected_rate"] == 1
    fr = list(X.episode_frames(X.select_episodes([tmp_path])[0]))
    assert len(fr) == 30 and fr[0]["state"].shape == (4,) and fr[0]["action"].shape == (5,) and fr[0]["belly"]
    assert set(X.lerobot_features(240, 320)) == {"observation.images.belly", "observation.state", "action"}
    s = X.split([f"e{i}" for i in range(100)])
    assert 0 < len(s["val"]) < 25 and len(s["train"]) + len(s["val"]) == 100


def test_smoke_verdict(tmp_path):
    for k in range(10):
        _episode(tmp_path, k, success=k < 8)
    v = R.smoke_verdict(tmp_path)
    assert v["pass"] and v["episodes"] == 10 and v["successes"] == 8
