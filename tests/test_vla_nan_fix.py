"""INC-2026-12-04-01: claw_opening was NaN in every Gazebo row (the Gazebo claw plant has opening(), not .o), so the
LeRobot stats were NaN and SmolVLA trained on loss nan. The recorder reads either plant; the export never yields a
non-finite value and the v1 dataset uses the three finite state columns."""
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))
from gurdy4_core import vla_export as X  # noqa: E402


def test_opening_from_either_plant():
    from gurdy4_flight.vla_demos import claw_opening
    assert claw_opening(SimpleNamespace(plant=SimpleNamespace(o=0.05))) == 0.05          # numpy model
    assert claw_opening(SimpleNamespace(plant=SimpleNamespace(opening=lambda: 0.036))) == 0.036   # Gazebo
    assert math.isnan(claw_opening(SimpleNamespace(plant=None)))


def _ep(tmp, state):
    d = tmp / "00000_seed1"
    (d / "belly").mkdir(parents=True)
    (d / "belly/0.png").write_bytes(b"x")
    rows = [{"k": i, "t": i / 10, "state": state, "action": [0, 0, 0, 1, 0], "belly": "belly/0.png"} for i in range(12)]
    (d / "steps.jsonl").write_text("\n".join(json.dumps(r) for r in rows).replace("NaN", "NaN") + "\n")
    (d / "meta.json").write_text(json.dumps({"success": True, "plan_seed": 1, "record_hz": 10}))
    return d


def test_v1_state_is_the_three_finite_columns(tmp_path):
    d = _ep(tmp_path, [0.01, -0.02, 0.05, float("nan")])                                  # the Gazebo v1 rows
    fr = list(X.episode_frames(d))
    assert X.STATE_NAMES == ["claw_ex", "claw_ey", "yaw_err"] and fr[0]["state"].shape == (3,)
    assert X.lerobot_features(240, 320)["observation.state"]["shape"] == (3,)
    assert all(math.isfinite(v) for f in fr for v in list(f["state"]) + list(f["action"]))


def test_export_refuses_a_non_finite_used_value(tmp_path):
    d = _ep(tmp_path, [float("nan"), -0.02, 0.05, 0.03])
    with pytest.raises(ValueError, match="non-finite"):
        list(X.episode_frames(d))
    assert X.selection_report([tmp_path])["rejected_nonfinite"] == 1
