"""INC-2026-11-30-03 (held-out v5 claw try 1, results/claw_mission_test/20261130_140522): the re-centre returned "done"
after 3 shifts with the claw 11.2 mm from the box (tolerance 3 mm); the claw closed 12.9 mm off along the pads, the box
pitched about the pad line and fell out in the climb. Replays on that trace (tests/data/heldout_v5_try1_*):
* the re-centre never accepts a residual over its tolerance: it keeps shifting within its budgets, or fails WITH the
  reason (never a silent close);
* squaring up (palm-stop yaw hold) has its own budget: the 8.7 deg turn no longer uses up the position shifts;
* from the measured end state the remaining shifts converge (kinematic replay, planted feet: commands, not friction);
* the pre-close check refuses the try-1 close state (11.9 mm along the pads, pads 20 mm wide) and accepts try 2's."""
import csv
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
from gurdy4_core.robot import apply_variants, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_modes.missions import Ctx, PreCloseCheck, Recentre, StepFailed, claw_mission  # noqa: E402
from gurdy4_modes.state import Code, Result  # noqa: E402
from gurdy4_walk.recentre import TOL_M, YAW_TOL, offset_body, shift_targets, wrap_mod90  # noqa: E402

FAIL = ROOT / "tests/data/heldout_v5_try1_20261130_140522_recentre.csv"
PASS2 = ROOT / "tests/data/heldout_v5_try2_20261130_140647_close.csv"
FLAGS = {"claw_palm_stop": True, "claw_recentre": True}
RCFG = apply_variants(load_robot(), FLAGS)
TCP = tuple(URDFModel.from_xacro(claw_palm_stop="true").point("claw_tcp")[:2])


def _rows(p):
    return [{k: (float(v) if k != "run" else v) for k, v in r.items()} for r in csv.DictReader(open(p))]


def _row(rows, t):
    return min(rows, key=lambda r: abs(r["t"] - t))


def _q(r):
    return [[r[f"{j}_{i}"] for j in ("hip_yaw", "hip_pitch", "knee")] for i in range(4)]


def _err(r):
    return offset_body((r["x"], r["y"]), r["yaw"], (r["box_x"], r["box_y"]), TCP)


def _robot(get, shift_body):
    return SimpleNamespace(state=lambda: SimpleNamespace(x=get()["x"], y=get()["y"], legs_moving=False),
                           yaw=lambda: get()["yaw"], object_xy=lambda: (get()["box_x"], get()["box_y"]),
                           object_yaw=lambda: get()["box_yaw"], tcp_body_xy=TCP, shift_body=shift_body, rcfg=RCFG)


def _scripted(states, after_end="stay"):
    """Each shift_body call moves the robot to the next MEASURED settled state of the trace (what Gazebo did)."""
    st = SimpleNamespace(i=0, calls=[])

    def shift_body(dx, dy, dyaw=0.0, dz=0.0):
        st.calls.append((dx, dy, dyaw))
        st.i = min(st.i + 1, len(states) - 1)
        return Result(True)
    return st, Ctx(mm=SimpleNamespace(robot=_robot(lambda: states[st.i], shift_body), flags=FLAGS))


def test_the_trace_shows_the_failure():
    rows = _rows(FAIL)
    e_end = _err(_row(rows, 30.0))
    assert math.hypot(*e_end) > 0.011                                    # 11.2 mm left at "done: re-centre"
    assert abs(math.degrees(_row(rows, 28.75)["box_yaw"] - _row(rows, 28.75)["yaw"])) > 8.5   # crouch left 8.7 deg
    assert abs(_err(_row(rows, 30.4))[0]) > 0.011                       # along the pads at the close


def test_replay_never_accepts_the_11mm_residual_and_counts_squaring_separately():
    """The 3 shifts Gazebo executed (settled states 28.75 -> 29.20 -> 29.25 -> 30.00) end 11.2 mm off. The old step
    returned done there; now the two clamped 4 deg turns are squaring shifts, the third is position shift 1 of 6, and
    the step keeps going instead of accepting."""
    rows = _rows(FAIL)
    states = [_row(rows, t) for t in (28.75, 29.20, 29.25, 30.00)]
    st, c = _scripted(states)
    step = Recentre()
    step.start(c)
    for _ in range(3):
        assert step.done(c) is False
    assert step.n_yaw == 2 and step.n == 1
    assert step.done(c) is False                                         # at the 11.2 mm state: shift again, not done
    assert len(st.calls) == 4 and math.hypot(st.calls[-1][0], st.calls[-1][1]) > 0.010


def test_if_the_offset_never_shrinks_the_step_fails_with_the_reason():
    """Feet that keep slipping back (the robot stays at the measured 11.2 mm state): after its budgets the step FAILS
    with what is left; the mission never reaches the close."""
    rows = _rows(FAIL)
    _, c = _scripted([_row(rows, 30.00)])
    step = Recentre()
    step.start(c)
    with pytest.raises(StepFailed, match=r"still 1[23]\.\d mm from the object \(tolerance 3 mm\).*not closing the claw"):
        for _ in range(20):
            if step.done(c):
                break
    assert step.n == step.max_iters


def test_kinematic_replay_from_the_measured_end_state_converges():
    """From the measured 30.00 s state (joints, body, box), the remaining shifts (planted feet, IK) bring the claw within
    3 mm and the body within 1 deg of square, every target inside the joint limits."""
    from gurdy4_core.leg_load import LegKin
    kin = LegKin(URDFModel.from_xacro(claw_palm_stop="true"), 4)
    r0 = _row(_rows(FAIL), 30.00)
    st = SimpleNamespace(**{k: r0[k] for k in ("x", "y", "yaw", "box_x", "box_y", "box_yaw")}, q=_q(r0))

    def shift_body(dx, dy, dyaw=0.0, dz=0.0):
        tg, fault = shift_targets(kin, st.q, (dx, dy), dyaw=dyaw, dz=dz)
        if fault:
            return Result(False, Code.WRONG_MODE, fault)
        c_, s_ = math.cos(st.yaw), math.sin(st.yaw)
        st.x, st.y, st.yaw, st.q = st.x + c_ * dx - s_ * dy, st.y + s_ * dx + c_ * dy, st.yaw + dyaw, tg
        return Result(True)
    c = Ctx(mm=SimpleNamespace(robot=_robot(lambda: vars(st), shift_body), flags=FLAGS))
    step = Recentre()
    step.start(c)
    for _ in range(20):
        if step.done(c):
            break
    else:
        pytest.fail("no convergence")
    e = offset_body((st.x, st.y), st.yaw, (st.box_x, st.box_y), TCP)
    assert math.hypot(*e) <= TOL_M and abs(wrap_mod90(st.box_yaw - st.yaw)) <= YAW_TOL


def _close_ctx(r):
    return Ctx(mm=SimpleNamespace(robot=_robot(lambda: r, None), flags=FLAGS))


def test_pre_close_check_refuses_the_try1_close_and_accepts_try2():
    r1 = _row(_rows(FAIL), 30.40)                                        # "start: claw close" in try 1
    with pytest.raises(StepFailed, match=r"\+11\.\d mm off the claw along the pads \(the pads are 20 mm wide\): refusing"):
        PreCloseCheck().start(_close_ctx(r1))
    r2 = _row(_rows(PASS2), 30.50)                                       # "start: claw close" in try 2 (PASS)
    assert abs(_err(r2)[0]) < 0.005
    assert PreCloseCheck().start(_close_ctx(r2))


def test_pre_close_check_sits_right_before_the_close():
    mm = SimpleNamespace(flags=dict(FLAGS), robot=SimpleNamespace(rcfg=RCFG))
    names = [type(s).__name__ for s in claw_mission(Ctx(mm=mm), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=0.04).steps]
    i = names.index("PreCloseCheck")
    assert names[i - 1] == "LowerToPalm" and names[i + 1] == "ClawCmd"
    mm.flags["claw_recentre"] = False                                    # object position unknown: no check added
    assert "PreCloseCheck" not in [type(s).__name__ for s in claw_mission(Ctx(mm=mm), "box", (1.5, 0.0), (0.0, 0.0),
                                                                           obj_height_m=0.04).steps]
