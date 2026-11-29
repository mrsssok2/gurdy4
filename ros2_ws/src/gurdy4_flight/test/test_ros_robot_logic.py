"""RosRobot logic without ROS (a fake session stands in for rclpy + Gazebo): contact estimate per leg pose, teleport
walking, heading-frame twist + velocity integrator, rigid-leg pose timing, finger commands and the force estimate."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight.ros_robot import FINGER_P_GAIN, RosRobot, standing_heights  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402

CFG, FLAGS, RCFG = load_all(flight_enabled=True, claw_controller=True)
H = standing_heights(RCFG)


class FakeSession:
    def __init__(self, rigid=True):
        self.rigid = rigid
        self.p, self.v, self.rpy, self.t = np.array([0.0, 0.0, H["land"]]), np.zeros(3), (0.0, 0.0, 0.0), 0.0
        self.joints, self.box = {}, None
        self.twists, self.joint_cmds, self.poses = [], {}, []

    def wait(self, dt):
        self.t += dt

    def send_twist(self, vx, vy, vz, en):
        self.twists.append((vx, vy, vz, en))

    def send_joint(self, n, q):
        self.joint_cmds[n] = q

    def send_claw_effort(self, u):
        self.claw_efforts = getattr(self, "claw_efforts", []) + [u]

    def set_pose(self, m, x, y, z):
        self.poses.append((m, x, y, z))
        self.p = np.array([x, y, z - 0.01])


def test_standing_heights_from_urdf():
    assert abs(H["land"] - 0.164) < 0.002 and H["crouch"] < H["stand"] < H["tall"]


def test_contact_estimate_and_teleport():
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (1.0, 2.0))
    assert s.poses[-1][:3] == ("gurdy4", 1.0, 2.0)
    st = r.state()
    assert st.feet_contact == 4 and st.z == 0.0
    s.p[2] += 0.3
    s.v[2] = 0.2
    st = r.state()
    assert st.feet_contact == 0 and abs(st.z - 0.3) < 1e-9


def test_twist_is_heading_frame_and_integrator_only_in_the_air():
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.arm(); r.enable_flight_controller(True)
    s.rpy = (0.0, 0.0, math.pi / 2)                   # facing +y
    r.set_velocity(0.0, 0.5, 0.0)                     # world +y = heading +x
    r.step(0.05)
    vx, vy, vz, en = s.twists[-1]
    assert en and abs(vx - 0.5) < 1e-9 and abs(vy) < 1e-9
    assert np.allclose(r.vi, 0.0)                     # on the ground: no integration
    s.p[2] += 0.5
    for _ in range(20):
        r.step(0.05)
    assert r.vi[1] > 0                                 # airborne, v = 0 < command: integrates


def test_rigid_legs_report_the_pose_after_the_move_time():
    s = FakeSession(rigid=True)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("land")
    assert r.state().legs_moving
    for _ in range(14):
        r.step(0.05)
    assert not r.state().legs_moving and not s.joint_cmds          # rigid: nothing published


def test_joint_legs_wait_for_the_joint_states():
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("crouch")
    assert s.joint_cmds["hip_pitch_2"] == RCFG["legs"]["poses"]["crouch"][1]
    for _ in range(20):
        r.step(0.05)
    assert r.state().legs_moving                                    # no joint states yet: not reached
    for i in range(4):
        for j, q in zip(("hip_yaw", "hip_pitch", "knee"), RCFG["legs"]["poses"]["crouch"]):
            s.joints[f"{j}_{i}"] = q
    r.step(0.05)
    assert not r.state().legs_moving


def test_finger_commands_and_force_estimate():
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0), obj=dict(name="box", mass_kg=0.08))
    r.plant.command(0.0, 5.0)
    assert s.joint_cmds["finger_left_joint"] == 0.0
    for _ in range(4):                                   # past the 0.15 s startup window after the command
        s.joints.update(finger_left_joint=0.024, finger_right_joint=0.024)    # stalled on a 48 mm object
        s.t += 0.05
        r.plant.sample()
    assert abs(r.plant.opening() - 0.048) < 1e-12
    assert r.plant.force() == min(RCFG["claw"]["grip_force_n"], FINGER_P_GAIN * 0.024)
    for _ in range(2):
        s.joints.update(finger_left_joint=0.002, finger_right_joint=0.002)
        s.t += 0.05
        r.plant.sample()
    assert r.plant.force() == 1.0


def test_finger_gain_matches_the_xacro():
    import xml.etree.ElementTree as ET
    from gurdy4_core.urdf_model import expand_xacro
    root = ET.fromstring(expand_xacro(gazebo="true", joint_ctrl="true"))
    f = [p for p in root.iter("plugin") if p.findtext("joint_name") == "finger_left_joint"][0]
    assert float(f.findtext("p_gain")) == FINGER_P_GAIN
    assert float(f.findtext("cmd_max")) == RCFG["claw"]["grip_force_n"]


def test_rigid_legs_always_use_the_land_height():
    s = FakeSession(rigid=True)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.set_leg_pose("stand")
    for _ in range(14):
        r.step(0.05)
    st = r.state()
    assert st.feet_contact == 4 and st.z == 0.0


# ------------------------------------------------------------------ Gazebo claw run 2026-11-27 13:41 (findings)
def _crouch_replay(order=None):
    """Joint states of the land -> crouch leg sequence, with the base resting on its lowest feet (level body)."""
    from gurdy4_core.leg_load import LegKin
    from gurdy4_core.urdf_model import URDFModel
    from gurdy4_walk.leg_sequence import LegSequence
    kin = LegKin(URDFModel.from_xacro())
    P = RCFG["legs"]["poses"]
    params = dict(CFG["leg_sequence"])
    if order is not None:
        params["order"] = order
    seq = LegSequence([list(P["land"])] * 4, [list(P["crouch"])] * 4, RCFG["legs"]["angles_deg"], params, kin=kin)
    q = [list(P["land"]) for _ in range(4)]
    out = []
    while not seq.done:
        tg = seq.update(0.05, q)
        q = [[a + max(-0.1, min(0.1, b - a)) for a, b in zip(ql, tl)] for ql, tl in zip(q, tg)]
        base = -min(kin.foot(i, q[i])[2] for i in range(4)) + RCFG["legs"]["foot_radius"]
        out.append(([list(x) for x in q], base))
    return out


def test_standing_through_a_leg_sequence_is_never_airborne():
    """Finding 1: standing, motors off, legs moving land -> crouch. The old estimate (base z minus the TARGET pose
    height) reported z 2-5 cm and 0 feet for ~102 samples (Gazebo grader: motors_off_in_air 103). The state must come
    from the MEASURED joints (FK): all planted feet on the floor."""
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.leg_pose = "crouch"                                   # the target, as set_leg_pose leaves it
    bad = 0
    for q, base in _crouch_replay():
        s.p = np.array([0.0, 0.0, base])
        s.joints = {f"{j}_{i}": q[i][k] for i in range(4) for k, j in enumerate(("hip_yaw", "hip_pitch", "knee"))}
        st = r.state()
        bad += st.z > 0.02 or st.feet_contact < 3
    assert bad == 0


def test_really_airborne_is_still_detected_with_joint_states():
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    P = RCFG["legs"]["poses"]["land"]
    s.joints = {f"{j}_{i}": P[k] for i in range(4) for k, j in enumerate(("hip_yaw", "hip_pitch", "knee"))}
    s.p = np.array([0.0, 0.0, H["land"] + 0.30])
    st = r.state()
    assert st.feet_contact == 0 and abs(st.z - 0.30) < 1e-6


def test_lowering_sequence_order_keeps_the_fingers_off_the_object():
    """Finding 2: in the run's sequence the 4 cm body shifts of the side legs (along the finger axis) happened with the
    fingertips already below the 4 cm box top: the open finger swept 26 mm into the box (replayed offline with the
    first sequence). Now the feet are re-placed at land height and the body is lowered last with all feet planted:
    every shift happens with the fingertips above the box."""
    from gurdy4_core.urdf_model import URDFModel
    m = URDFModel.from_xacro()
    tcp_z = m.point("claw_tcp")[2]
    half_open = RCFG["claw"]["max_opening"] / 2 - 0.004
    box_w, box_h = 0.05, 0.04

    def worst(order):
        rep = _crouch_replay(order)
        from gurdy4_core.leg_load import LegKin
        kin = LegKin(m)
        f0 = np.array([kin.foot(i, rep[0][0][i]) for i in range(4)])
        w = np.inf
        for q, base in rep:
            feet = np.array([kin.foot(i, q[i]) for i in range(4)])
            planted = [i for i in range(4) if feet[i][2] <= feet[:, 2].min() + 0.003]
            dy = abs((f0[planted, 1] - feet[planted, 1]).mean())
            if base + tcp_z < box_h:
                w = min(w, half_open - (dy + box_w / 2))
        return w
    assert worst(None) >= 0.010


def test_finger_force_estimate_is_zero_while_the_fingers_move():
    """Finding: the run reported 5.0 N grip force without an object: the effort estimate (P x error, clipped) is the
    controller's drive force while the fingers MOVE, not a squeeze. Only a stalled finger reports force."""
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0), obj=dict(name="box", mass_kg=0.08))
    r.plant.command(0.0, 5.0)
    for k in range(5):                                              # closing freely at ~0.2 m/s per finger
        s.joints.update(finger_left_joint=0.045 - 0.01 * k, finger_right_joint=0.045 - 0.01 * k)
        s.t += 0.05
        r.plant.sample()
    assert r.plant.force() == 0.0
    for _ in range(5):                                              # stalled on an object at 24 mm per finger
        s.joints.update(finger_left_joint=0.024, finger_right_joint=0.024)
        s.t += 0.05
        r.plant.sample()
    assert r.plant.force() == min(RCFG["claw"]["grip_force_n"], FINGER_P_GAIN * 0.024)


def test_grader_motors_off_in_air_zero_for_the_standing_crouch_but_counts_a_real_cut():
    """The grader rule is unchanged (z > 2 cm and disarmed = a sample with the motors off in the air); its input is
    now the FK state. Replaying the Gazebo crouch (disarmed, standing) gives 0; a disarmed robot 30 cm up counts."""
    from types import SimpleNamespace
    from gurdy4_flight.mission_runs import Recorder
    from gurdy4_modes.state import Mode
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    r.leg_pose = "crouch"
    mm = SimpleNamespace(mode=Mode.STANDING, takeoff_stage=None, _land_xy=None, events=[])
    rec = Recorder(mm, r)
    for q, base in _crouch_replay():
        s.p = np.array([0.0, 0.0, base])
        s.joints = {f"{j}_{i}": q[i][k] for i in range(4) for k, j in enumerate(("hip_yaw", "hip_pitch", "knee"))}
        rec.sample(0.05)
    assert rec.motors_off_in_air == 0
    s.p = np.array([0.0, 0.0, 0.5])                        # really in the air with the motors off
    rec.sample(0.05)
    assert rec.motors_off_in_air == 1


# ------------------------------------------------------------------ Gazebo claw run 2026-11-27 14:25 (replay)
def _replay_close(rows_hook=None, fixture="claw_run_20261127_142550_close.csv", t_close=22.30, flags=None):
    """Replay the measured finger joints / box pose of a Gazebo run (default 20261127_142550, 22.15-23.10 s) through
    the real GzClawPlant + Claw. Returns (robot, list of (t, claw state, force))."""
    import csv
    from pathlib import Path
    rows = list(csv.DictReader(open(Path(__file__).resolve().parents[4] / "tests/data" / fixture)))
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, flags or FLAGS, RCFG, MockWorld(), (1.4935, 0.004), obj=dict(name="box", mass_kg=0.08))
    out, closed = [], False
    for row in rows:
        t = float(row["t"])
        s.t = t
        s.p = np.array([float(row["x"]), float(row["y"]), float(row["base_z"])])
        s.box = (float(row["box_x"]), float(row["box_y"]), float(row["box_z"]))
        s.joints.update(finger_left_joint=float(row["finger_l"]), finger_right_joint=float(row["finger_r"]))
        if rows_hook:
            rows_hook(t, s)
        if not closed and t >= t_close - 1e-9:
            assert r.claw.close()
            closed = True
        r.plant.sample()
        r.claw.update(0.05)
        out.append((t, r.claw.state, r.plant.force()))
    return r, out


def test_replay_of_the_real_grasp_stays_holding_when_the_box_is_lifted():
    """In the run the box was gripped (fingers stalled at 52 mm, box rose 13 mm with the body), then one finger
    settled 0.4 mm in one 50 ms sample (6.4 mm/s) and the claw declared 'lost'. A sub-mm settle is not a slip."""
    r, out = _replay_close()
    states = [s for _, s, _ in out]
    assert "holding" in states and states[-1] == "holding" and r.claw.secured, out[-4:]
    assert "lost" not in states


def test_replay_no_force_reported_before_the_fingers_touch():
    """The run reported 5.0 N on the first closing sample (fingers commanded but not moving yet)."""
    _, out = _replay_close()
    before_contact = [f for t, _, f in out if t < 22.55]
    assert max(before_contact) == 0.0, [(t, f) for t, _, f in out if t < 22.6]


def test_a_real_slip_is_still_detected_at_once():
    def hook(t, s):
        if t >= 23.0:                                    # the box drops out: fingers close on nothing
            q = max(0.0, 0.026 - 0.1 * (t - 23.0) / 2)   # both fingers closing at 0.05 m/s each
            s.joints.update(finger_left_joint=q, finger_right_joint=q)
    r, out = _replay_close(hook)
    assert out[-1][1] == "lost" and not r.claw.secured
    t_lost = next(t for t, st, _ in out if st == "lost")
    assert t_lost <= 23.0 + 0.151                         # opening shrinks 4 mm in < 0.1 s -> immediate


# ------------------------------------------------------------------ Gazebo claw run 2026-11-28 03:36 (replay)
CARRY = dict(fixture="claw_run_20261128_033634_carry.csv", t_close=22.50)


def test_replay_carry_stays_holding_while_both_fingers_swing_together():
    """Run 03:36: the box stayed clamped (opening exactly 50.0 mm, box 6 cm off the floor) while the body shifted
    along the finger axis; BOTH fingers slid together by up to 6 mm (nothing centres two force-capped fingers). The
    per-finger speed (64 mm/s) read as travel -> 0 N for 3 samples -> a false 'lost'. Travel = opening rate."""
    r, out = _replay_close(**CARRY)
    states = [s for _, s, _ in out]
    assert "holding" in states and "lost" not in states and r.claw.secured
    held = [f for t, st, f in out if st == "holding" and t > 23.5]
    assert min(held) >= 2.0, min(held)                      # the squeeze estimate never drops while it is clamped


def test_replay_carry_real_drop_is_still_detected():
    def hook(t, s):
        if t >= 27.0:                                    # box gone: the fingers close on nothing (opening shrinks)
            q = max(0.0, 0.025 - 0.05 * (t - 27.0))
            s.joints.update(finger_left_joint=q, finger_right_joint=q)
    r, out = _replay_close(hook, **CARRY)
    t_lost = next(t for t, st, _ in out if st == "lost")
    assert 27.0 <= t_lost <= 27.151 and not r.claw.secured


# ------------------------------------------------------------------ coupled claw (flag claw_coupled)
COUPLED = {**FLAGS, "claw_coupled": True}


def test_coupled_plant_maps_claw_commands_to_one_squeeze_effort():
    from gurdy4_flight.ros_robot import CoupledGzClawPlant
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, COUPLED, RCFG, MockWorld(), (0.0, 0.0), obj=dict(name="box", mass_kg=0.08))
    assert isinstance(r.plant, CoupledGzClawPlant)
    r.plant.command(RCFG["claw"]["max_opening"], 5.0)
    assert s.claw_efforts[-1] == 5.0 and r.plant.force() == 0.0            # opening: no squeeze
    r.plant.command(0.0, 9.0)
    assert s.claw_efforts[-1] == -RCFG["claw"]["grip_force_n"]             # never above the servo rating
    r.plant.command(0.03, 5.0)
    assert s.claw_efforts[-1] == 0.0                                       # "hold where it is"
    assert not s.joint_cmds                                                # no finger position topics in this mode
    assert not isinstance(RosRobot(FakeSession(rigid=False), CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0),
                                   obj=dict(name="box", mass_kg=0.08)).plant, CoupledGzClawPlant)


import pytest  # noqa: E402


@pytest.mark.parametrize("kw", [dict(), CARRY])
def test_coupled_replays_of_both_gazebo_traces_stay_holding(kw):
    """Both recorded runs (14:25 lift, 03:36 carry), finger joints replayed through the coupled plant + claw logic."""
    r, out = _replay_close(flags=COUPLED, **kw)
    states = [s for _, s, _ in out]
    assert "holding" in states and "lost" not in states and r.claw.secured
    assert max(f for _, _, f in out) <= RCFG["claw"]["grip_force_n"]
    assert all(f == 0.0 for t, st, f in out if st == "closing" and t < kw.get("t_close", 22.30) + 0.15)


def test_coupled_real_drop_is_still_detected():
    def hook(t, s):
        if t >= 27.0:
            q = max(0.0, 0.025 - 0.05 * (t - 27.0))
            s.joints.update(finger_left_joint=q, finger_right_joint=q)
    r, out = _replay_close(hook, flags=COUPLED, **CARRY)
    t_lost = next(t for t, st, _ in out if st == "lost")
    assert 27.0 <= t_lost <= 27.151 and not r.claw.secured


def test_trace_has_the_flight_layer_command_integrator_and_twist():
    """The landing slide of Gazebo run 20261129_095337 could not be explained without these columns."""
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    d = r.trace_extra()
    assert d["tw_on"] == 0 and d["cmd_vx"] == 0.0
    r.arm(); r.enable_flight_controller(True)
    s.p[2] += 0.5
    s.rpy = (0.0, 0.0, math.pi / 2)
    r.set_velocity(0.0, 0.2, -0.1)
    for _ in range(4):
        r.step(0.05)
    d = r.trace_extra()
    assert (d["cmd_vx"], d["cmd_vy"], d["cmd_vz"]) == (0.0, 0.2, -0.1)
    assert d["vi_y"] == pytest.approx(r.vi[1]) and d["vi_y"] > 0
    assert (d["tw_x"], d["tw_y"], d["tw_z"], 1) == pytest.approx(s.twists[-1][:3] + (1,))
    assert d["tw_on"] == 1 and d["tw_x"] == pytest.approx(0.2 + r.vi[1])     # world +y = heading +x
    assert "v_x" in d and "v_y" in d


def test_recorder_trace_has_the_landing_target_and_the_hold_point():
    from types import SimpleNamespace
    from gurdy4_flight.mission_runs import Recorder
    from gurdy4_modes.state import Mode
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    mm = SimpleNamespace(mode=Mode.FLYING, takeoff_stage=None, _land_xy=(1.4953, -0.0043), _pos_hold=(1.5, 0.0, 0.6))
    rec = Recorder(mm, r)
    rec._trace(r.state())
    mm.mode, mm._pos_hold = Mode.LANDING, None
    rec._trace(r.state())
    import csv, io
    rows = list(csv.DictReader(io.StringIO(rec.trace_csv())))
    assert (rows[0]["land_x"], rows[0]["hold_x"], rows[0]["hold_y"]) == ("", "1.50000", "0.00000")
    assert (rows[1]["land_x"], rows[1]["land_y"], rows[1]["hold_x"]) == ("1.49530", "-0.00430", "")


def test_box_offset_uses_the_body_pose_at_the_box_stamp():
    """/box/odom is 20 Hz: pairing it with the newest body pose read up to 22 mm of false offset during a 0.45 m/s leg
    shift (held-out v2 traces). The trace now uses the body pose at the box odometry stamp."""
    from types import SimpleNamespace
    from gurdy4_flight.pose_buffer import PoseBuffer
    from gurdy4_flight.ros_robot import box_in_body
    S = SimpleNamespace(poses=PoseBuffer(), t=1.05)
    for k in range(22):                                      # body moving +x at 0.45 m/s, yaw 90 deg
        S.poses.add(0.05 * k, (0.45 * 0.05 * k, 0.0, 0.164), (0.0, 0.0, math.pi / 2))
    S.box, S.box_rpy, S.box_t = (0.45 * 1.00, 0.0, 0.06), (0.0, 0.1, 1.5), 1.00   # held under the claw, stamp 1.00 s
    d = box_in_body(S)
    assert d["box_age"] == pytest.approx(0.05) and d["box_pitch"] == 0.1
    assert d["box_bx"] == pytest.approx(0.0, abs=1e-9) and d["box_by"] == pytest.approx(0.0, abs=1e-9)
    assert d["box_bz"] == pytest.approx(0.06 - 0.164)
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    d = r.trace_extra()
    assert d["box_bx"] == "" and d["claw_u"] == "" and d["pad_fn_l"] == ""      # no box, no coupled claw, no sensor
    assert d["pad_state_l"] == d["pad_state_r"] == "no_sensor"


# ------------------------------------------------------------------ finger pad contacts (INC-2026-11-29-09)
def _mock_pad_contacts(s, box_w=0.05, squeeze=5.0, mass=0.08):
    """What the pad contact sensors would publish for a 50 mm box centred under the claw, from the finger joints:
    4 points per pad at the corners of the 20 mm x 39 mm overlap (pads 50..110 mm below base_link, box centre 96 mm),
    each carrying a quarter of the squeeze and of the box weight. World frame = body frame + s.p (level body)."""
    from types import SimpleNamespace as N
    if s.joints.get("finger_left_joint", 1.0) + s.joints.get("finger_right_joint", 1.0) > box_w + 1e-4:
        return None                                                  # not touching: gz publishes nothing
    msgs = {}
    for side, sgn in (("left", 1), ("right", -1)):
        pts = [(x, sgn * box_w / 2, z) for x in (-0.01, 0.01) for z in (-0.071, -0.110)]
        msgs[side] = N(contacts=[N(
            collision1=N(name=f"gurdy4::finger_{side}::finger_{side}_collision"), collision2=N(name="box::link::collision"),
            positions=[N(x=x + s.p[0], y=y + s.p[1], z=z + s.p[2]) for x, y, z in pts],
            depths=[1e-4] * 4,
            # gz convention (diagnostic 20261129_170847): body_1_wrench = the force the pad (collision1) puts ON the box
            wrenches=[N(body_1_wrench=N(force=N(x=0.0, y=-sgn * squeeze / 4, z=mass * 9.81 / 8)),
                        body_2_wrench=N(force=N(x=0.0, y=sgn * squeeze / 4, z=-mass * 9.81 / 8))) for _ in pts])])
    return msgs


def test_pad_contact_columns_record_the_squeeze_during_a_mock_grasp():
    """The finger-effort columns read 0 in every sample of the 2026-11-29 Gazebo claw runs (INC-2026-11-29-09). The
    pad contact sensors replace them: a mock grasp through the coupled claw logic + the recorder must log no contact
    while open, then the squeeze, the weight carried, the contact height and the patch size while holding."""
    import csv, io
    from types import SimpleNamespace
    from gurdy4_flight.mission_runs import Recorder
    from gurdy4_flight.pose_buffer import PoseBuffer
    from gurdy4_flight.ros_robot import pad_points_from_msg
    from gurdy4_modes.state import Mode
    s = FakeSession(rigid=False)
    r = RosRobot(s, CFG, COUPLED, RCFG, MockWorld(), (0.0, 0.0), obj=dict(name="box", mass_kg=0.08))
    s.poses, s.pads, s.claw_efforts = PoseBuffer(), {}, []           # pads {} = subscribed, nothing yet
    s.pad_msgs = {}
    s.box = (float(s.p[0]), float(s.p[1]), 0.025)                    # the box under the claw ("object seen")
    rec = Recorder(SimpleNamespace(mode=Mode.STANDING, takeoff_stage=None, _land_xy=None, _pos_hold=None), r)
    s.joints.update(finger_left_joint=0.045, finger_right_joint=0.045)
    assert r.claw.close().ok
    q = 0.045
    for _ in range(80):                                               # 4 s at 20 Hz: close at 30 mm/s, stall on 50 mm
        s.t += 0.05
        s.poses.add(s.t, tuple(s.p), s.rpy)
        if s.claw_efforts and s.claw_efforts[-1] < 0:
            q = max(0.025, q - 0.03 * 0.05 / 2)
        s.joints.update(finger_left_joint=q, finger_right_joint=q)
        m = _mock_pad_contacts(s)
        if m:
            for side in ("left", "right"):
                s.pads[side] = (s.t, pad_points_from_msg(m[side], side))
                s.pad_msgs[side] = s.pad_msgs.get(side, 0) + 1
        r.plant.sample()
        r.claw.update(0.05)
        rec._trace(r.state())
    assert r.claw.state == "holding"
    rows = list(csv.DictReader(io.StringIO(rec.trace_csv())))
    assert "eff_finger_l" not in rows[0]
    first = rows[0]
    # open, nothing received yet: "no_messages", and no made-up numbers (INC-2026-11-29-10)
    assert (first["pad_state_l"], first["pad_msgs_l"], first["pad_n_l"], first["pad_fn_l"]) == ("no_messages", "0", "", "")
    held = [row for row in rows if row["claw_state"] == "holding"]
    assert held
    for row in held[-5:]:
        for side in ("l", "r"):
            assert row[f"pad_n_{side}"] == "4"
            assert float(row[f"pad_fn_{side}"]) == pytest.approx(5.0, abs=1e-6)            # the squeeze on the box
            assert float(row[f"pad_fz_{side}"]) == pytest.approx(-0.08 * 9.81 / 2, abs=1e-6)
            assert float(row[f"pad_zc_{side}"]) == pytest.approx(-0.0905, abs=1e-6)
            assert float(row[f"pad_xs_{side}"]) == pytest.approx(0.02) and float(row[f"pad_zs_{side}"]) == pytest.approx(0.039)
        assert float(row["claw_u"]) == -RCFG["claw"]["grip_force_n"] and float(row["pad_age"]) == pytest.approx(0.0)
        assert row["pad_state_l"] == "contact" and int(row["pad_msgs_l"]) > 0
    # the box leaves the pads: gz stops publishing, and a message older than PAD_STALE_S reads as no contact
    s.t += 0.2
    s.poses.add(s.t, tuple(s.p), s.rpy)
    d = r.trace_extra()
    assert d["pad_n_l"] == 0 and d["pad_fn_l"] == 0.0 and d["pad_age"] == pytest.approx(0.2) and d["pad_state_l"] == "no_contact"


def test_pad_columns_are_empty_without_the_sensor_and_the_wiring_is_logging_only():
    import xml.etree.ElementTree as ET
    import yaml
    from gurdy4_core.urdf_model import expand_xacro
    from gurdy4_flight.ros_robot import PAD_COLS, pad_contact_summary
    from types import SimpleNamespace
    d = pad_contact_summary(SimpleNamespace(pads=None, t=1.0))
    assert d.pop("pad_state_l") == d.pop("pad_state_r") == "no_sensor" and all(v == "" for v in d.values())
    on = expand_xacro(gazebo="true", joint_ctrl="true", claw_coupled="true", claw_controllers_yaml="/x/c.yaml", pad_contacts="true")
    off = expand_xacro(gazebo="true", joint_ctrl="true", claw_coupled="true", claw_controllers_yaml="/x/c.yaml")
    sensors = [e for e in ET.fromstring(on).iter("sensor") if e.get("type") == "contact"]
    assert [e.findtext("contact/collision") for e in sensors] == ["finger_left_collision", "finger_right_collision"]
    # the Contact system reads the topic from <contact><topic> only (INC-2026-11-29-10: a sensor-level <topic> was ignored)
    assert [e.findtext("contact/topic") for e in sensors] == ["/gurdy4/pad_left/contacts", "/gurdy4/pad_right/contacts"]
    assert all(e.find("topic") is None for e in sensors)
    assert "gz-sim-contact-system" in on and "gz-sim-contact-system" not in off and 'type="contact"' not in off
    assert 'state_interface name="effort"' not in on                          # the dead effort interface is gone
    # logging only: the same links, joints, collisions and plugins apart from the Contact system
    def body(x):
        e = ET.fromstring(x)
        return ([ET.tostring(c).strip() for c in e.findall("link/collision")], [j.get("name") for j in e.iter("joint")],
                sorted(str(p.get("name")) for p in e.iter("plugin") if "Contact" not in str(p.get("name"))))
    assert body(on) == body(off)
    root = Path(__file__).resolve().parents[4]
    launch = (root / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert 'DeclareLaunchArgument("pad_contacts", default_value="false")' in launch and "bridge_pads.yaml" in launch
    br = yaml.safe_load((root / "ros2_ws/src/gurdy4_bringup/config/bridge_pads.yaml").read_text())
    assert [b["ros_type_name"] for b in br] == ["ros_gz_interfaces/msg/Contacts"] * 2
    assert "pad_contacts:=true" in (root / "scripts/mission_inside.sh").read_text()
    assert len(PAD_COLS) == 17


def test_pad_parser_on_the_real_gazebo_message():
    """The first /gurdy4/pad_left/contacts message of the diagnostic (robot crouched, claw closed on the 80 g box): 4
    points at the corners of the 20 mm x 34 mm overlap, and the force ON THE PAD = body_2_wrench (pad = collision1):
    pushed outward (+y, the left pad) by 4.44 N, and down by 0.39 N (half the box weight)."""
    import yaml
    from types import SimpleNamespace
    from gurdy4_flight.pose_buffer import PoseBuffer
    from gurdy4_flight.ros_robot import pad_contact_summary, pad_points_from_msg

    def ns(o):
        if isinstance(o, dict):
            return SimpleNamespace(**{k: ns(v) for k, v in o.items()})
        return [ns(v) for v in o] if isinstance(o, list) else o
    root = Path(__file__).resolve().parents[4]
    msg = ns(yaml.safe_load((root / "tests/data/pad_contact_diag_20261129_170847_left.yaml").read_text()))
    pts = pad_points_from_msg(msg, "left")
    assert len(pts) == 4 and pad_points_from_msg(msg, "right") == []
    F = np.sum([f for _, f, _ in pts], axis=0)
    assert F[1] == pytest.approx(4.444, abs=0.01) and F[2] == pytest.approx(-0.392, abs=0.01)
    t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
    S = SimpleNamespace(t=t, poses=PoseBuffer(), pads={"left": (t, pts)}, pad_msgs={"left": 1})
    S.poses.add(t - 0.01, (0.0, 0.0, 0.117), (0.0, 0.0, 0.0))
    S.poses.add(t + 0.01, (0.0, 0.0, 0.117), (0.0, 0.0, 0.0))
    d = pad_contact_summary(S)
    assert d["pad_state_l"] == "contact" and d["pad_n_l"] == 4 and d["pad_fn_l"] == pytest.approx(4.444, abs=0.01)
    assert d["pad_xs_l"] == pytest.approx(0.020, abs=1e-4) and d["pad_zs_l"] == pytest.approx(0.0337, abs=2e-4)
    assert d["pad_state_r"] == "no_messages" and d["pad_n_r"] == ""
