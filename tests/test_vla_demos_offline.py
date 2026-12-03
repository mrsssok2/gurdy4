"""Grasp VLA teacher demos on the OFFLINE numpy robot (dev smoke, CPU): the scripted claw mission records only its grasp
window, rows at 10 Hz in sim time, success = the model's ground truth, and the export selects them."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_core import vla_export as X  # noqa: E402
from gurdy4_flight.mission_runs import offline_backend  # noqa: E402
from gurdy4_flight.vla_demos import record_episode  # noqa: E402


def test_two_offline_demos_record_the_grasp_window_only(tmp_path):
    for k, seed in enumerate((3, 11)):
        d = record_episode(offline_backend, seed, tmp_path, k)
        meta = json.loads((d / "meta.json").read_text())
        rows = [json.loads(x) for x in (d / "steps.jsonl").read_text().splitlines()]
        assert meta["outcome"] in ("success", "fail") and meta["plan_seed"] == seed, meta
        assert len(rows) >= 10 and all(r["belly"] for r in rows)
        assert any(r["action"][3] == 1.0 for r in rows) and rows[0]["action"][3] == 0.0     # the close is inside
        dt = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
        assert min(dt) > 0.099 and max(dt) < 0.151                                      # 10 Hz in sim time
    rep = X.selection_report([tmp_path])
    assert rep["recorded"] == 2 and rep["selected"] == rep["success"]


def test_deadline_stops_new_episodes(tmp_path, monkeypatch):
    """VLA_DEADLINE (epoch s): no episode starts unless it can end before it (estimate VLA_EP_EST_S, default 120 s)."""
    import time
    from gurdy4_flight.vla_demos import run_vla_demos
    monkeypatch.setenv("VLA_DEADLINE", str(time.time() + 30))
    res = run_vla_demos(offline_backend, out_dir=tmp_path)
    assert res["diag"]["outcomes"] == [] and res["diag"]["stopped_by_deadline"] is True and res["pass"] is False
