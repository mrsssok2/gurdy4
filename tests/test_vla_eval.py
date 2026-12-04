"""Grasp VLA eval (flag vla_grasp): the VLA grasp step on the offline numpy robot with a FAKE policy, the episode
order, the held-out sha guard, and the pre-registered verdict (docs/vla_plan.md)."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))
spec = importlib.util.spec_from_file_location("vla_eval", ROOT / "scripts/vla_eval.py")
E = importlib.util.module_from_spec(spec)
spec.loader.exec_module(E)


class TeacherLikeVLA:
    """Shift toward the box until within 2 mm, then grip, then lift (what the teacher does)."""

    def __init__(self):
        self.ms = []

    def reset(self):
        pass

    def act(self, state, rgb, task=""):
        self.ms.append(5.0)
        ex, ey, yaw = state
        if math.hypot(ex, ey) > 0.002:
            return [ex, ey, 0.0, 0.0, 0.0]
        return [0.0, 0.0, 0.0, 1.0, 1.0]


class DeadVLA(TeacherLikeVLA):
    def act(self, state, rgb, task=""):
        self.ms.append(5.0)
        return [0.0, 0.0, 0.0, 1.0, 1.0]                    # grips at once, wherever it is


def test_vla_step_and_scripted_on_the_offline_robot():
    from gurdy4_flight.mission_runs import offline_backend
    from gurdy4_flight.vla_grasp import run_case
    case = {"id": "t1", "box_xy": [1.5, 0.1], "box_yaw_deg": 0, "land_offset": [0.012, -0.006]}
    s = run_case(offline_backend, case, "scripted")
    v = run_case(offline_backend, case, "vla", TeacherLikeVLA())
    assert s["outcome"] == "success" and v["outcome"] == "success", (s, v)
    assert v["vla_calls"] >= 2 and v["vla_shifts"] >= 1 and v["false_secured"] is False


def test_episode_order_alternates_and_covers_both_controllers():
    eps = E.episodes("dev", 3)                                     # round 2: + 1 end-to-end run per case per controller
    assert len(eps) == 2 * 2 * 3 + 2 * 2 and [e[0] for e in eps] == list(range(16))
    per = {(r, c): [x[3] for x in eps if x[1] == r and x[2] == c] for _, r, c, _, _ in eps}
    assert all(sorted(v) == ["scripted", "vla"] for v in per.values())
    assert eps[0][3] != eps[2][3]                                   # the first controller alternates per case


def test_heldout_sha_guard(monkeypatch):
    monkeypatch.setenv("EXPECT_SHA", "0" * 64)
    with pytest.raises(SystemExit, match="REFUSED"):
        E.cases("heldout")


def _row(ctrl, ok, run=1, **kw):
    return {"controller": ctrl, "outcome": "success" if ok else "fail", "run": run, "vla_ms": [5.0] * 10 if ctrl == "vla" else [], **kw}


def test_verdict_rule():
    rows = [_row("scripted", True), _row("vla", True), _row("scripted", False), _row("vla", True)]
    v = E.verdict(rows, 2, 1)
    assert all(v["checks"].values()) and v["verdict"].startswith("VLA NOT WORSE") and "NOT RUN" in v["verdict"]
    rows[1] = _row("vla", False, dropped=True)
    rows[3] = _row("vla", False)
    v = E.verdict(rows, 2, 1)
    assert not v["checks"]["success_not_lower"] and v["verdict"].startswith("SCRIPTED GRASP STAYS")
    slow = [_row("scripted", True), {**_row("vla", True), "vla_ms": [150.0] * 10}]
    assert E.verdict(slow, 1, 1)["checks"]["rate_10hz_p95_le_100ms"] is False
