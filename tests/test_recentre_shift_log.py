"""INC-2026-12-03-01 follow-up: every re-centre shift is logged (commanded dx, dy, dyaw in the body frame, the object
estimate the step used, the error before the shift), and a replay of the 2026-12-03 Gazebo trace shows the failing
motion was NOT commanded: the 6th shift asked for a few mm forward while the robot slid 52 mm backward."""
import csv
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))
from gurdy4_modes.missions import Ctx, Recentre, StepFailed  # noqa: E402
from gurdy4_modes.state import Result  # noqa: E402

TRACE = ROOT / "tests/data/claw_vision_1203_recentre.csv"
SETTLED = (26.00, 26.40, 26.80, 27.20, 27.60, 28.00, 28.40)   # legs settled before each shift (trace), last = failure


def _states():
    rows = {round(float(r["t"]), 2): r for r in csv.DictReader(open(TRACE))}
    return [{k: float(rows[t][k]) for k in ("x", "y", "yaw", "cam_x", "cam_y")} for t in SETTLED]


def _ctx(states):
    st = SimpleNamespace(i=0, calls=[], events=[])

    def shift_body(dx, dy, dyaw=0.0, dz=0.0):
        st.calls.append((dx, dy, dyaw))
        st.i = min(st.i + 1, len(states) - 1)
        return Result(True)
    g = lambda: states[st.i]  # noqa: E731
    robot = SimpleNamespace(state=lambda: SimpleNamespace(x=g()["x"], y=g()["y"], legs_moving=False),
                            yaw=lambda: g()["yaw"], object_xy=lambda: (g()["cam_x"], g()["cam_y"]),
                            object_yaw=lambda: 0.0, tcp_body_xy=(0.0, 0.0), shift_body=shift_body)
    mm = SimpleNamespace(robot=robot, flags={"claw_palm_stop": True, "claw_recentre": True},
                         _ev=lambda kind, text: st.events.append((kind, text)))
    return st, Ctx(mm=mm)


def test_every_shift_is_logged_with_the_command_and_the_estimate_used():
    st, c = _ctx(_states())
    step = Recentre()
    step.start(c)
    with pytest.raises(StepFailed, match="still 5[89]"):
        for _ in range(20):
            step.done(c)
    assert len(step.shifts) == 6 == len(st.calls)
    for s, call in zip(step.shifts, st.calls):
        assert (s["dx"], s["dy"], s["dyaw"]) == pytest.approx(call)
        assert {"obj_x", "obj_y", "err_mm", "kind"} <= set(s)
    ev = [t for k, t in st.events if k == "recentre"]
    assert len(ev) == 6 and "shift 6" in ev[-1] and "object (" in ev[-1]


def test_replay_the_slide_was_not_commanded():
    states = _states()
    st, c = _ctx(states)
    step = Recentre()
    step.start(c)
    with pytest.raises(StepFailed):
        for _ in range(20):
            step.done(c)
    dx6 = step.shifts[5]["dx"]
    assert 0 < dx6 < 0.006                                             # shift 6 asked for < 6 mm forward ...
    assert states[6]["x"] - states[5]["x"] < -0.05                     # ... the robot went 52 mm backward
    got = [states[i + 1]["x"] - states[i]["x"] for i in range(5)]       # shifts 1-5: same sign as asked, under-achieved
    assert all(g > 0 for g in got) and sum(got) < sum(s["dx"] for s in step.shifts[:5])


def test_claw_summary_carries_the_shift_log():
    s = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/mission_runs.py").read_text()
    assert 'r.diag["recentre_shifts"]' in s and 'k == "recentre"' in s
