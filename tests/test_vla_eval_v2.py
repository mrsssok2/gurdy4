"""Grasp VLA eval round 2 (held-out v2): INC-2026-12-04-03 fixed (knocked over = tilt > 30 deg or moved > 3 cm BEFORE the
close; tilt logged in degrees at the close and 5 s after the lift; "held tilted > 30 deg" its own metric, not a
knock-over), the end-to-end claw mission with each controller as the grasp, and the unchanged decision rule incl. the
end-to-end criterion. Offline numpy robot + a teacher-like fake policy; no suite content is read here."""
import importlib.util
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))
spec = importlib.util.spec_from_file_location("vla_eval", ROOT / "scripts/vla_eval.py")
E = importlib.util.module_from_spec(spec)
spec.loader.exec_module(E)
sys.path.insert(0, str(ROOT / "tests"))
from test_vla_eval import TeacherLikeVLA  # noqa: E402


def test_knock_metrics_use_the_pose_at_the_close():
    from gurdy4_flight.vla_grasp import box_metrics
    case_xy = (1.5, 0.1)
    upright_close = (1.505, 0.102, 0.02, 0.0, math.radians(3))
    tilted_after = (1.6, 0.1, 0.09, math.radians(40), 0.0)
    m = box_metrics(upright_close, tilted_after, case_xy, held_after=True)
    assert m["knocked_over"] is False and m["held_tilted"] is True
    assert abs(m["tilt_close_deg"] - 3.0) < 0.01 and abs(m["tilt_after_lift_deg"] - 40.0) < 0.01
    m = box_metrics((1.5, 0.1, 0.02, math.radians(35), 0.0), tilted_after, case_xy, held_after=False)
    assert m["knocked_over"] is True and m["held_tilted"] is False                # tipped before the close
    m = box_metrics((1.54, 0.1, 0.02, 0.0, 0.0), None, case_xy, held_after=False)
    assert m["knocked_over"] is True and m["moved_close_m"] > 0.03                 # pushed 4 cm before the close
    m = box_metrics(None, None, case_xy, held_after=False)
    assert m["knocked_over"] is False and m["tilt_close_deg"] is None              # never closed: nothing measured


def test_offline_grasp_logs_the_numbers_and_e2e_delivers_home():
    from gurdy4_flight.mission_runs import offline_backend
    from gurdy4_flight.vla_grasp import run_case
    case = {"id": "t1", "box_xy": [1.5, 0.1], "box_yaw_deg": 0, "land_offset": [0.01, -0.005]}
    g = run_case(offline_backend, case, "vla", TeacherLikeVLA())
    assert g["outcome"] == "success" and g["tilt_close_deg"] is not None and "held_tilted" in g
    for ctrl, client in (("scripted", None), ("vla", TeacherLikeVLA())):
        e = run_case(offline_backend, case, ctrl, client, kind="e2e")
        assert e["kind"] == "e2e" and e["outcome"] == "success", e
        assert e["delivered_err_m"] <= 0.15 and e["dropped_in_air"] == 0


def test_v2_episode_list_grasp_x3_plus_e2e_x1():
    eps = E.episodes("dev", 1)
    assert len(eps) == 2 * 2 * 2 and {e[4] for e in eps} == {"grasp", "e2e"}
    import os
    os.environ.pop("EXPECT_SHA", None)
    n = len(E.episodes("heldout_v2", 3))
    assert n == 30 * 2 * 3 + 30 * 2


def _r(ctrl, ok, kind="grasp", **kw):
    return {"controller": ctrl, "outcome": "success" if ok else "fail", "run": 1, "kind": kind,
            "vla_ms": [5.0] * 4 if ctrl == "vla" else [], **kw}


def test_rule_includes_end_to_end_and_reports_held_tilted():
    rows = [_r("scripted", True), _r("vla", True, held_tilted=True),
            _r("scripted", True, "e2e"), _r("vla", True, "e2e")]
    v = E.verdict(rows, 1, 1)
    assert all(v["checks"].values()) and v["verdict"].startswith("VLA NOT WORSE")
    assert v["totals"]["vla"]["held_tilted"] == 1 and "held_tilted" not in v["checks"]
    rows[3] = _r("vla", False, "e2e")
    v = E.verdict(rows, 1, 1)
    assert v["checks"]["e2e_success_not_lower"] is False and v["verdict"].startswith("SCRIPTED GRASP STAYS")
