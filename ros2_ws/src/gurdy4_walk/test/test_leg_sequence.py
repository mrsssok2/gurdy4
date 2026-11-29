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


def foot_up(q):
    """per leg: is its foot >= 1 cm above the lowest foot (FK, body frame)?"""
    z = [KIN.foot(i, q[i])[2] for i in range(4)]
    return [zi > min(z) + 0.01 for zi in z]


def test_phase_order_and_count():
    s = seq()                                                       # stand -> land: land body is higher: raise first
    labels = [p[0] for p in s.phases]
    assert labels[:4] == ["raise 1/4", "raise 2/4", "raise 3/4", "raise 4/4"] and len(labels) == 24
    assert labels[4:9] == ["leg 0: shift", "leg 0: lift", "leg 0: swing", "leg 0: place", "leg 0: unshift"]
    assert [l.split(":")[0] for l in labels[4::5]] == ["leg 0", "leg 2", "leg 1", "leg 3"]
    low = [p[0] for p in seq("land", "crouch").phases]              # lowering: re-place the feet first, lower last
    assert low[-4:] == ["lower 1/4", "lower 2/4", "lower 3/4", "lower 4/4"] and low[0] == "leg 0: shift"


def test_reaches_the_target_exactly_with_one_foot_up_at_a_time():
    for a, b in (("stand", "land"), ("land", "crouch"), ("crouch", "land"), ("land", "stand")):
        s = seq(a, b)
        q, trace = run(s)
        assert s.done and not s.fault, (a, b, s.fault)
        assert all(abs(q[i][j] - POSES[b][j]) < 0.05 for i in range(4) for j in range(3))
        ups = [foot_up(qq) for _, qq in trace]
        assert max(sum(u) for u in ups) == 1, (a, b)                # never two feet off the floor
        assert all(any(u[i] for u in ups) for i in range(4))        # every leg was lifted once


def test_old_support_yaw_mode_yaws_the_neighbours_towards_the_lifted_leg():
    s = seq(mode="support_yaw")
    lift0 = dict(s.phases)["leg 0: lift"]
    # leg 0 at 0 deg; neighbours 1 (90 deg) and 3 (270 deg) yaw towards it: -0.25 and +0.25
    assert math.isclose(lift0[1][0], -0.25) and math.isclose(lift0[3][0], 0.25) and lift0[2][0] == 0.0
    un = dict(s.phases)["leg 0: unshift"]
    assert un[1][0] == 0.0 and un[3][0] == 0.0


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
    """Between consecutive phases, every foot that is on the floor in both stays put in the WORLD: body-frame foot
    change = minus the body motion (shift, or the height step). No loaded foot slides."""
    import numpy as np
    for a, b in (("stand", "land"), ("land", "crouch")):
        s = seq(a, b)
        prev = [list(POSES[a])] * 4
        for label, cur in s.phases:
            fp = np.array([KIN.foot(i, prev[i]) for i in range(4)])
            fc = np.array([KIN.foot(i, cur[i]) for i in range(4)])
            on = [i for i in range(4) if fp[i][2] <= fp[:, 2].min() + 0.003 and fc[i][2] <= fc[:, 2].min() + 0.003]
            d = fc[on] - fp[on]
            assert np.allclose(d, d.mean(axis=0), atol=2e-4), (a, b, label, d)   # all planted feet move together
            prev = cur


def test_body_shift_load_model_puts_hip_yaw_under_its_rating_with_margin():
    from gurdy4_core.leg_load import margins
    from gurdy4_core.robot import load_robot
    r, m = margins(KIN.model, load_robot(), mode="body_shift", shift_m=CFG["leg_sequence"]["shift_m"])
    assert r["hip_yaw"]["lifted_x"] >= 2.0 and r["knee"]["lifted_x"] >= 2.0 and r["knee"]["stand_x"] >= 2.0
    assert m >= 0.02                                                      # CoM >= 2 cm inside the 3-foot support
    r_old, _ = margins(KIN.model, load_robot(), mode="support_yaw", support_yaw=0.25)
    assert r_old["hip_yaw"]["lifted_x"] < 1.0                             # the old sequence overloaded hip yaw


# ------------------------------------------------------------------ Gazebo claw run 2026-11-28 04:12 (replay)
def _stand_rows():
    import csv
    return list(csv.DictReader(open(ROOT / "tests/data/claw_run_20261128_041201_stand.csv")))


def _q(row):
    return [[float(row[f"{j}_{i}"]) for j in ("hip_yaw", "hip_pitch", "knee")] for i in range(4)]


def test_replay_restarted_stand_sequence_is_rejected_as_infeasible():
    """At 48.10 s the mission asked for 'stand' again while the landing's stand sequence was mid-phase (leg 0 lifted,
    body shifted). Planned from that state, 52 targets were outside the joint limits (knee_0 -1.49 < -1.2); the joints
    sat at their limits for 21 s. A plan beyond the limits must fault at once, with the reason."""
    row = next(r for r in _stand_rows() if abs(float(r["t"]) - 48.10) < 1e-6)
    # adaptive_shift off: this test checks the joint-limit rejection itself (with the adaptive shift the planner finds a
    # smaller feasible shift, and the support-referenced shift (INC-2026-11-29-03) plans it too; the real fix for run
    # 04:12 is that the same-pose request no longer restarts: tested below)
    s = LegSequence(_q(row), [list(POSES["stand"])] * 4, ANG, {**CFG["leg_sequence"], "adaptive_shift": False, "shift_ref": "body"}, kin=KIN)
    assert s.fault and "joint limit" in s.fault and not s.done


def test_replay_stand_from_the_real_landing_stance_is_feasible():
    row = next(r for r in _stand_rows() if abs(float(r["t"]) - 47.60) < 1e-6)
    s = LegSequence(_q(row), [list(POSES["stand"])] * 4, ANG, CFG["leg_sequence"], kin=KIN)
    assert not s.fault
    q, _ = run(s)
    assert s.done and all(abs(q[i][j] - POSES["stand"][j]) < 0.05 for i in range(4) for j in range(3))


def test_same_pose_request_does_not_restart_a_running_sequence():
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight/test"))
    import test_ros_robot_logic as T
    from gurdy4_flight.numpy_robot import NumpyRobot
    from gurdy4_modes.mock import MockWorld
    cfg, flags, rcfg = load_all(leg_step_sequence=True)
    s = T.FakeSession(rigid=False)
    rows = _stand_rows()
    land = next(r for r in rows if abs(float(r["t"]) - 47.60) < 1e-6)
    s.joints.update({f"{j}_{i}": v for i, l in enumerate(_q(land)) for j, v in zip(("hip_yaw", "hip_pitch", "knee"), l)})
    r = T.RosRobot(s, cfg, flags, rcfg, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("stand")                       # the landing commands stand
    first = r.seq
    for _ in range(9):                            # 0.45 s: mid-phase
        r.step(0.05)
    r.set_leg_pose("stand")                       # the mission's "legs stand" step asks again
    assert r.seq is first and r.legs_moving
    nr = NumpyRobot(rcfg, cfg, flags, world=MockWorld())
    nr.set_leg_pose("land")
    seq0 = nr.seq
    nr.step(0.5)
    nr.set_leg_pose("land")
    assert nr.seq is seq0


def test_mission_legs_step_fails_at_once_with_the_sequence_fault():
    from gurdy4_modes.missions import Ctx, Legs, StepFailed
    from types import SimpleNamespace
    row = next(r for r in _stand_rows() if abs(float(r["t"]) - 48.10) < 1e-6)
    bad = LegSequence(_q(row), [list(POSES["stand"])] * 4, ANG, {**CFG["leg_sequence"], "adaptive_shift": False, "shift_ref": "body"}, kin=KIN)
    robot = SimpleNamespace(seq=bad, state=lambda: SimpleNamespace(leg_pose="stand", legs_moving=True))
    step = Legs("stand")
    try:
        step.done(Ctx(mm=SimpleNamespace(robot=robot)))
        raise AssertionError("no failure")
    except StepFailed as e:
        assert "joint limit" in str(e)


# ------------------------------------------------------------------ Gazebo claw dev run 2026-11-28 05:47 (replay)
def test_replay_land_sequence_after_recentre_adapts_the_body_shift():
    """After the re-centre (body moved ~2 cm over the feet), crouch -> land with the standard 4 cm shift needed
    hip_yaw_1 = 0.605 rad (limit 0.60): the plan was rejected. The shift is now reduced per leg (5 mm steps, >= 25 mm)
    until the plan is inside the joint limits."""
    import csv
    row = next(csv.DictReader(open(ROOT / "tests/data/claw_run_20261128_054728_before_land.csv")))
    q = [[float(row[f"{j}_{i}"]) for j in ("hip_yaw", "hip_pitch", "knee")] for i in range(4)]
    old = {**CFG["leg_sequence"], "shift_ref": "body"}                  # the shift rule the run used
    fixed = LegSequence(q, [list(POSES["land"])] * 4, ANG, {**old, "adaptive_shift": False, "order_search": False},
                        kin=KIN)
    assert fixed.fault and "hip_yaw_1" in fixed.fault                    # what the run did (no fix)
    a = LegSequence(q, [list(POSES["land"])] * 4, ANG, old, kin=KIN)     # the adaptive shift alone (dev fix 05:47)
    assert not a.fault and min(a.shifts.values()) < 0.04
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, CFG["leg_sequence"], kin=KIN)   # default (support-referenced)
    assert not s.fault, s.fault
    assert all(0.025 - 1e-9 <= sh <= 0.04 + 1e-9 for sh in s.shifts.values())
    q_end, _ = run(s)
    assert s.done and all(abs(q_end[i][j] - POSES["land"][j]) < 0.05 for i in range(4) for j in range(3))
    # the PLANNED targets: in every phase at most one foot is off the floor (the harness's rate-limited joint
    # interpolation between targets is not the planned motion over the large crouch -> land raise)
    assert max(sum(foot_up(tg)) for _, tg in s.phases) == 1


def test_nominal_sequences_keep_the_full_shift():
    s = seq("stand", "land")
    assert set(s.shifts.values()) == {0.04}


# ------------------------------------------------------------------ Gazebo vision dev run 2026-11-29 06:28 (replay)
def _stance(name):
    import csv
    row = next(csv.DictReader(open(ROOT / "tests/data" / name)))
    return [[float(row[f"{j}_{i}"]) for j in ("hip_yaw", "hip_pitch", "knee")] for i in range(4)]


def edge_margin(tg, i):
    """With leg i off the floor: how far the body origin (~ the CoM) lies inside the line through its two planted
    neighbour feet, on the side away from foot i (negative = outside the support: it would tip)."""
    n = 4
    fl, fr, fi = KIN.foot((i - 1) % n, tg[(i - 1) % n]), KIN.foot((i + 1) % n, tg[(i + 1) % n]), KIN.foot(i, tg[i])
    ex, ey = fr[0] - fl[0], fr[1] - fl[1]
    L = math.hypot(ex, ey)
    nx, ny = -ey / L, ex / L
    if nx * (fi[0] - fl[0]) + ny * (fi[1] - fl[1]) > 0:
        nx, ny = -nx, -ny
    return -(nx * fl[0] + ny * fl[1])                    # signed distance of (0, 0) from the edge, towards the inside


def check_plan(s, end="land"):
    """Every planned target inside the URDF limits, one foot up at a time, the CoM >= min_shift_m inside the support
    edge in every lifted phase, and the sequence ends on the target pose."""
    joints = KIN.model.joints
    for _, tg in s.phases:
        for i, qq in enumerate(tg):
            for j, v in zip(("hip_yaw", "hip_pitch", "knee"), qq):
                jt = joints[f"{j}_{i}"]
                assert jt.lower - 1e-6 <= v <= jt.upper + 1e-6
    assert max(sum(foot_up(tg)) for _, tg in s.phases) == 1
    for label, tg in s.phases:
        if label.endswith((": lift", ": swing")):
            i = int(label.split()[1].rstrip(":"))
            assert edge_margin(tg, i) >= CFG["leg_sequence"].get("min_shift_m", 0.025) - 1e-3, (label, edge_margin(tg, i))
    q_end, _ = run(s)
    assert s.done and all(abs(q_end[i][j] - POSES[end][j]) < 0.05 for i in range(4) for j in range(3))


OLD_RULE = {**CFG["leg_sequence"], "shift_ref": "body"}


def test_replay_vision_run_land_after_a_23_mm_recentre_reproduces_the_fault_in_the_fixed_order():
    """INC-2026-11-29-03: the logged stance before "legs land" (hip yaws +0.15 / +0.34 / -0.07 / -0.40 after a 23 mm
    re-centre) with the body-referenced shift in the fixed order 0, 2, 1, 3 needs hip_yaw_1 = 0.648 rad: exactly the
    Gazebo fault."""
    q = _stance("claw_run_20261129_062859_before_land.csv")
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, {**OLD_RULE, "order_search": False}, kin=KIN)
    assert s.fault and "hip_yaw_1 = 0.648" in s.fault


def test_replay_vision_run_0628_the_old_rule_with_the_order_search_had_almost_no_com_margin():
    """The first fix (0d01e19: order search on the body-referenced shift) found a joint-feasible order (0, 3, 1, 2,
    "full 4 cm shifts"), but the body sat ~2 cm off-centre over its feet, so with leg 0 up the CoM was only ~4 mm inside
    the support edge (design minimum 25 mm): a tip risk hidden behind a nominal shift. Hence the support-referenced
    shift (INC-2026-11-29-03)."""
    q = _stance("claw_run_20261129_062859_before_land.csv")
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, OLD_RULE, kin=KIN)
    assert not s.fault and s.order_searched and s.order != tuple(OLD_RULE["order"])
    m = min(edge_margin(tg, int(lb.split()[1].rstrip(":"))) for lb, tg in s.phases if lb.endswith((": lift", ": swing")))
    assert m < 0.010, m


def test_replay_vision_run_0628_land_is_planned_from_the_recentred_stance():
    q = _stance("claw_run_20261129_062859_before_land.csv")
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, CFG["leg_sequence"], kin=KIN)
    assert not s.fault, s.fault
    check_plan(s)


def test_replay_vision_run_0658_every_order_fails_with_the_body_referenced_shift():
    """INC-2026-11-29-03, second vision run: after a 34.5 mm + 4.3 deg re-centre (hip yaws +0.39 / +0.41 / -0.13 /
    -0.57) no leg order is feasible with the old rule: the order search falls back and faults with the logged
    hip_yaw_1 = 0.672 rad (the stance at the planning instant t = 25.65 s)."""
    q = _stance("claw_run_20261129_065856_before_land.csv")
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, OLD_RULE, kin=KIN)
    assert s.fault and "hip_yaw_1 = 0.672" in s.fault


def test_replay_vision_run_0658_land_with_the_support_referenced_shift():
    q = _stance("claw_run_20261129_065856_before_land.csv")
    s = LegSequence(q, [list(POSES["land"])] * 4, ANG, CFG["leg_sequence"], kin=KIN)
    assert not s.fault, s.fault
    check_plan(s)


def test_support_and_body_rules_are_identical_in_a_symmetric_stance():
    for a, b in (("stand", "land"), ("land", "crouch"), ("crouch", "land"), ("land", "stand")):
        x, y = seq(a, b), seq(a, b, shift_ref="body")
        assert x.order == y.order and x.shifts == y.shifts
        assert all(abs(u - v) < 1e-5 for (_, p), (_, q) in zip(x.phases, y.phases)
                   for pu, qu in zip(p, q) for u, v in zip(pu, qu))


def _recentred(dx, dy, dyaw, pose="crouch"):
    """The crouch stance after the body moved (dx, dy) and turned dyaw with all feet planted (a claw re-centre)."""
    import numpy as np
    c = [list(POSES[pose])] * 4
    cy, sy = math.cos(-dyaw), math.sin(-dyaw)
    out = []
    for i in range(4):
        f = np.asarray(KIN.foot(i, c[i]))
        x, y = f[0] - dx, f[1] - dy
        out.append(list(KIN.ik(i, [cy * x - sy * y, sy * x + cy * y, f[2]], c[i])))
    return out


def test_land_after_any_recentre_up_to_40_mm_and_5_deg_keeps_the_com_margin():
    """Synthetic re-centres from the crouch (40 mm in 6 directions, yaw -5 / +5 deg): every plan is feasible, every
    foot reaches its target and the CoM stays >= min_shift_m inside the support in every lifted phase. (Offline sweep,
    144 cases: the old body-referenced rule was joint-feasible in all, but 71 of them had < 24 mm of real margin.)"""
    for r in (0.04,):
        for ang in range(0, 360, 60):
            for yaw in (-5, 5):
                q = _recentred(r * math.cos(math.radians(ang)), r * math.sin(math.radians(ang)), math.radians(yaw))
                s = LegSequence(q, [list(POSES["land"])] * 4, ANG, CFG["leg_sequence"], kin=KIN)
                assert not s.fault, (r, ang, yaw, s.fault)
                check_plan(s)
