"""One-leg-at-a-time pose change: phase order, one foot lifted at a time, support shift towards the lifted leg,
targets reached exactly, faults on a stuck joint, and the manager gate still waits for the whole sequence."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))
sys.path.insert(0, str(ROOT))

from gurdy4_core.leg_load import LegKin  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_walk.leg_sequence import LegSequence  # noqa: E402

CFG, _, RCFG = load_all()
POSES, ANG = RCFG["legs"]["poses"], RCFG["legs"]["angles_deg"]
KIN = LegKin(URDFModel.from_xacro())


def seq(a="stand", b="land", **p):
    return LegSequence([list(POSES[a])] * 4, [list(POSES[b])] * 4, ANG, {**CFG["leg_sequence"], **p}, kin=KIN)


def run(s, rate=2.0, dt=0.01, stuck=None, T=30.0):
    q = [list(x) for x in s.cmd]
    trace = []
    for _ in range(int(T / dt)):
        tg = s.update(dt, q)
        for i in range(4):
            for j in range(3):
                if stuck == (i, j):
                    continue
                q[i][j] += max(-rate * dt, min(rate * dt, tg[i][j] - q[i][j]))
        trace.append((s.label, [list(x) for x in q]))
        if s.done or s.fault:
            break
    return q, trace


def lifted(q, pose):
    """foot of each leg raised vs its pose? (hip pitch more negative than both the start and target pose)"""
    return [q[i][1] < min(POSES["stand"][1], POSES[pose][1]) - 0.1 for i in range(4)]


def test_phase_order_and_count():
    s = seq()
    labels = [p[0] for p in s.phases]
    assert len(labels) == 20 and labels[:5] == ["leg 0: shift", "leg 0: lift", "leg 0: swing", "leg 0: place", "leg 0: unshift"]
    assert [l.split(":")[0] for l in labels[::5]] == ["leg 0", "leg 2", "leg 1", "leg 3"]


def test_reaches_the_target_exactly_with_one_foot_up_at_a_time():
    s = seq()
    q, trace = run(s)
    assert s.done and not s.fault
    assert all(abs(q[i][j] - POSES["land"][j]) < 0.05 for i in range(4) for j in range(3))
    assert max(sum(lifted(qq, "land")) for _, qq in trace) == 1          # never two feet in the air
    assert any(lifted(qq, "land")[0] for _, qq in trace)                 # every leg was lifted at some point
    assert all(any(lifted(qq, "land")[i] for _, qq in trace) for i in range(4))


def test_old_support_yaw_mode_yaws_the_neighbours_towards_the_lifted_leg():
    s = seq(mode="support_yaw")
    lift0 = dict(s.phases)["leg 0: lift"]
    # leg 0 at 0 deg; neighbours 1 (90 deg) and 3 (270 deg) yaw towards it: -0.25 and +0.25
    assert math.isclose(lift0[1][0], -0.25) and math.isclose(lift0[3][0], 0.25) and lift0[2][0] == 0.0
    un = dict(s.phases)["leg 0: unshift"]
    assert un[1][0] == 0.0 and un[3][0] == 0.0


def test_reverse_land_to_stand_and_crouch():
    for a, b in (("land", "stand"), ("land", "crouch"), ("crouch", "land")):
        s = seq(a, b)
        q, _ = run(s)
        assert s.done, (a, b, s.fault)
        assert all(abs(q[i][j] - POSES[b][j]) < 0.05 for i in range(4) for j in range(3))


def test_stuck_joint_is_a_fault_not_a_done():
    s = seq()
    q, _ = run(s, stuck=(0, 2))                                       # knee 0 never moves
    assert not s.done and "knee_0" in s.fault and "timeout" in s.fault


def test_no_measurement_never_reports_done():
    s = seq()
    for _ in range(3000):
        s.update(0.01, None)
    assert not s.done and s.fault


sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))


def test_manager_gate_waits_for_the_whole_sequence_on_the_numpy_backend():
    from gurdy4_flight.numpy_robot import NumpyRobot
    from gurdy4_modes.manager import ModeManager
    from gurdy4_modes.mock import MockWorld
    from gurdy4_modes.state import Mode
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
    cfg, flags, rcfg = load_all(flight_enabled=True, leg_step_sequence=True)
    r = NumpyRobot(rcfg, cfg, flags, world=MockWorld())
    mm = ModeManager(r, MockWorld(), cfg, flags, rcfg)
    mm.run(1.5)
    assert mm.takeoff(0.6)
    t_arm = None
    for k in range(int(25 / 0.05)):
        r.step(0.05); mm.tick(0.05)
        if r.armed and t_arm is None:
            t_arm = k * 0.05
            assert not r.legs_moving and all(abs(r.q[i][j] - rcfg["legs"]["poses"]["land"][j]) < 0.05
                                             for i in range(4) for j in range(3))
        if mm.mode == Mode.FLYING:
            break
    assert t_arm is not None and t_arm > 5.0 and mm.mode == Mode.FLYING        # sequence ~7 s, then armed
    assert "leg sequence done" in " ".join(r.log)


def test_flag_off_keeps_the_old_simultaneous_move():
    from gurdy4_flight.numpy_robot import NumpyRobot
    from gurdy4_modes.mock import MockWorld
    cfg, flags, rcfg = load_all()
    r = NumpyRobot(rcfg, cfg, flags, world=MockWorld())
    r.set_leg_pose("land")
    assert r.seq is None and r.legs_moving


def test_body_shift_keeps_every_planted_foot_in_place():
    """In each shift / unshift phase the PLANTED feet do not move in the world: body-frame foot = old foot - shift.
    So no loaded foot slides (the hip-yaw load problem of the support_yaw mode)."""
    import numpy as np
    s = seq()
    ph = dict(s.phases)
    start = [list(POSES["stand"])] * 4
    for i in (0, 2, 1, 3):
        a = math.radians(ANG[i])
        sv = np.array([-0.04 * math.cos(a), -0.04 * math.sin(a), 0.0])
        before = start if i == 0 else ph[f"leg {[0, 2, 1, 3][[0, 2, 1, 3].index(i) - 1]}: unshift"]
        sh = ph[f"leg {i}: shift"]
        for k in range(4):
            moved = KIN.foot(k, sh[k]) - (KIN.foot(k, before[k]) - sv)
            assert np.linalg.norm(moved) < 1e-5, (i, k, moved)
        un = ph[f"leg {i}: unshift"]
        pl = ph[f"leg {i}: place"]
        for k in range(4):
            if k != i:
                assert np.linalg.norm(KIN.foot(k, un[k]) - (KIN.foot(k, pl[k]) + sv)) < 1e-5


def test_body_shift_load_model_puts_hip_yaw_under_its_rating_with_margin():
    from gurdy4_core.leg_load import margins
    from gurdy4_core.robot import load_robot
    r, m = margins(KIN.model, load_robot(), mode="body_shift", shift_m=CFG["leg_sequence"]["shift_m"])
    assert r["hip_yaw"]["lifted_x"] >= 2.0 and r["knee"]["lifted_x"] >= 2.0 and r["knee"]["stand_x"] >= 2.0
    assert m >= 0.02                                                      # CoM >= 2 cm inside the 3-foot support
    r_old, _ = margins(KIN.model, load_robot(), mode="support_yaw", support_yaw=0.25)
    assert r_old["hip_yaw"]["lifted_x"] < 1.0                             # the old sequence overloaded hip yaw
