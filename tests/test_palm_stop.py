"""Claw palm-stop variant (flag claw_palm_stop, default off; INC-2026-11-29-11): 36 mm fingers + a crouch 25.2 mm lower
so the claw housing bottom (the palm) sits 2 mm over the 40 mm box top at the close. Offline only (NOT RUN in Gazebo)."""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_core.checks import palm_stop_checks  # noqa: E402
from gurdy4_core.robot import apply_variants, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, expand_xacro  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402

RCFG = load_robot()
BOX_H = 0.040


def test_flag_on_by_default_and_the_variant_follows_it():
    """ON by default since held-out v4 passed 3/3 (user decision 2026-11-29); off = the 60 mm fingers and old crouch."""
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert flags["claw_palm_stop"] is True
    assert load_all()[2]["claw"]["finger_length"] == 0.036
    assert load_all(claw_palm_stop=False)[2]["claw"]["finger_length"] == 0.060
    _, f, r = load_all(claw_palm_stop=True)
    assert f["claw_palm_stop"] and r["claw"]["finger_length"] == 0.036
    assert r["legs"]["poses"]["crouch"] == RCFG["claw"]["palm_stop"]["crouch"] != RCFG["legs"]["poses"]["crouch"]
    assert load_robot()["claw"]["finger_length"] == 0.060                       # the file itself never changes


def test_the_box_height_is_the_one_the_variant_was_built_for():
    """The palm stop is for one object height: the claw scenarios all use the 40 mm box (the world file and every
    scenario block); a different height needs a different crouch."""
    T = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())
    sdf = (ROOT / "ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf").read_text()
    assert "<size>0.05 0.05 0.04</size>" in sdf and RCFG["claw"]["palm_stop"]["object_height_m"] == BOX_H
    blocks = [T["claw_mission"]] + [T[k]["claw_mission"] for k in T if k.startswith("heldout") and "claw_mission" in T[k]]
    assert len(blocks) >= 4 and all(b["object"]["height_m"] == BOX_H for b in blocks if "object" in b)


def test_xacro_finger_length_and_pad_from_robot_yaml():
    import xml.etree.ElementTree as ET
    for arg, L in (({}, 0.060), ({"claw_palm_stop": "true"}, 0.036)):
        root = ET.fromstring(expand_xacro(**arg))
        link = next(l for l in root.iter("link") if l.get("name") == "finger_left")
        size = [float(v) for v in link.find("collision/geometry/box").get("size").split()]
        assert size == pytest.approx([RCFG["claw"]["pad"]["width"], RCFG["claw"]["pad"]["thickness"], L])
    a, b = URDFModel.from_xacro(), URDFModel.from_xacro(claw_palm_stop="true")
    assert a.point("claw_tcp")[2] == pytest.approx(-0.110) and b.point("claw_tcp")[2] == pytest.approx(-0.086)
    assert a.total_mass() == pytest.approx(b.total_mass())                       # finger mass estimate kept (8 g)


def test_palm_stop_description_checks_all_pass():
    checks = palm_stop_checks()
    bad = [c.name for c in checks if not c.ok]
    assert not bad, bad
    v = {c.name: c.value for c in checks}
    assert v["[palm stop] palm clear of the object during the re-centre"] == pytest.approx(0.006, abs=2e-4)
    assert v["[palm stop] palm over the object top (at the close)"] == pytest.approx(0.002, abs=2e-4)
    assert v["[palm stop] finger tips above the floor (at the close)"] == pytest.approx(0.006, abs=2e-4)
    assert v["[palm stop] claw reach to floor (crouch)"] == pytest.approx(0.010, abs=2e-4)   # at the re-centre height


def test_offline_reach_is_geometric():
    """The numpy model now checks the close geometrically: the palm-stop crouch with the 60 mm fingers would drive the
    tips 18 mm into the floor (refused); the default crouch with 36 mm fingers leaves the palm 27 mm over the box."""
    from types import SimpleNamespace
    from gurdy4_flight.numpy_robot import NumpyRobot
    from gurdy4_flight.ros_robot import standing_heights

    def ok(cfg, pose_cfg):
        r = SimpleNamespace(cfg=cfg, MIN_PAD_OVERLAP_M=NumpyRobot.MIN_PAD_OVERLAP_M)
        return NumpyRobot.claw_heights_ok(r, standing_heights(pose_cfg)["crouch"], BOX_H)
    pv = apply_variants(RCFG, {"claw_palm_stop": True})
    assert ok(RCFG, RCFG) and ok(pv, pv)
    assert not ok(RCFG, pv)                                                      # 60 mm fingers in the lower crouch


@pytest.mark.parametrize("palm", (False, True))
def test_offline_claw_mission_passes_with_and_without_the_palm_stop(palm):
    from gurdy4_flight.mission_runs import offline_backend, run_claw
    ex = dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True)
    if palm:
        ex["claw_palm_stop"] = True
    res = run_claw(offline_backend, extra_flags=ex)
    assert res["pass"], {k: v for k, v in res["episodes"]["claw"]["checks"].items() if not v["ok"]}


def test_scripts_wire_the_flag_to_the_launch():
    claw = (ROOT / "scripts/claw_mission_test.sh").read_text()
    inside = (ROOT / "scripts/mission_inside.sh").read_text()
    launch = (ROOT / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert "${CLAW_PALM_STOP:+ claw_palm_stop}" in claw
    assert '*" claw_palm_stop "*) PALM=true' in inside and 'ARGS="$ARGS claw_palm_stop:=true"' in inside
    assert 'DeclareLaunchArgument("claw_palm_stop", default_value="false")' in launch and '" claw_palm_stop:=", claw_palm_stop' in launch


# ------------------------------------------------------------------ INC-2026-11-29-12: the re-centre twist
TRACE = ROOT / "tests/data/claw_palm_run_20261129_183245_recentre.csv"   # first palm-stop Gazebo run, 25.4-26.9 s


def _trace():
    import csv
    return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(TRACE))]


def _row(rows, t):
    return min(rows, key=lambda r: abs(r["t"] - t))


def _q(r):
    return [[r[f"{j}_{i}"] for j in ("hip_yaw", "hip_pitch", "knee")] for i in range(4)]


def _kin():
    from gurdy4_core.leg_load import LegKin
    return LegKin(URDFModel.from_xacro(), 4)


def _feet_world(kin, r):
    import math
    import numpy as np
    ro, p, y = r["roll"], r["pitch"], r["yaw"]
    cr, sr, cp, sp, cy, sy = math.cos(ro), math.sin(ro), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rm = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                   [-sp, cp * sr, cp * cr]])
    o = np.array([r["x"], r["y"], r["base_z"]])
    return [o + Rm @ kin.foot(i, _q(r)[i]) for i in range(4)]


def test_replay_the_twist_was_planted_feet_slipping_about_the_box_under_the_palm():
    """The shift commands were pure translations and the servos tracked them, but the feet slipped 11-25 mm in a
    rotation pattern while the palm rested on the box (body flat at the box top): the body turned about the box."""
    import math
    import numpy as np
    from gurdy4_walk.recentre import offset_body, shift_targets
    rows, kin = _trace(), _kin()
    a, b = _row(rows, 26.02), _row(rows, 26.42)                         # the second shift step
    tcp = URDFModel.from_xacro().point("claw_tcp")[:2]
    e = offset_body((a["x"], a["y"]), a["yaw"], (a["box_x"], a["box_y"]), tcp)
    tg, fault = shift_targets(kin, _q(a), tuple(e))
    assert not fault
    fa, ft = [kin.foot(i, _q(a)[i]) for i in range(4)], [kin.foot(i, tg[i]) for i in range(4)]
    implied = np.mean([(fa[i][0] * (ft[i][1] - fa[i][1]) - fa[i][1] * (ft[i][0] - fa[i][0])) / (fa[i][0] ** 2 + fa[i][1] ** 2)
                       for i in range(4)])
    assert abs(math.degrees(implied)) < 0.01                             # the command: a pure translation
    assert max(abs(x[0] - y[0]) for x, y in zip(tg, _q(b))) < 0.005      # tracked (hip yaw within 5 mrad)
    wa, wb = _feet_world(kin, a), _feet_world(kin, b)
    slip = [float(np.hypot(*(wb[i] - wa[i])[:2])) for i in range(4)]
    assert max(slip) > 0.020 and min(slip) > 0.010                       # every planted foot slid
    assert math.degrees(b["yaw"] - a["yaw"]) > 6.0                       # and the body turned
    win = [r for r in rows if 25.6 <= r["t"] <= 26.8]
    palm_gap = min(r["base_z"] for r in win) - 0.050 - 0.040              # palm 50 mm under base_link, box 40 mm tall
    assert abs(palm_gap) < 0.0005                                         # the palm sat on the box
    assert max(np.hypot(r["box_x"] - win[0]["box_x"], r["box_y"] - win[0]["box_y"]) for r in win) < 0.001   # box still


def test_the_recentre_height_clears_the_box_with_the_measured_gazebo_offset():
    """Model 2 mm gap -> Gazebo 0 mm (body 1.4 mm lower at rest, 0.6 mm more while shifting). The re-centre now runs
    at recentre_gap_m (6 mm) and lowers the last final_lower_m (4 mm) only afterwards, all feet planted."""
    from gurdy4_flight.ros_robot import standing_heights
    rows = _trace()
    old_model_body = 0.092
    measured_drop = old_model_body - min(r["base_z"] for r in rows if 25.6 <= r["t"] <= 26.8)
    assert 0.0015 < measured_drop < 0.0025
    pv = apply_variants(RCFG, {"claw_palm_stop": True})
    ps = pv["claw"]["palm_stop"]
    h = standing_heights(pv)["crouch"]
    assert h == pytest.approx(0.096, abs=2e-4) and ps["recentre_gap_m"] - ps["final_lower_m"] == pytest.approx(ps["palm_gap_m"])
    assert (h - measured_drop) - 0.050 - BOX_H >= 0.0035                  # >= 3.5 mm of palm clearance with that offset


def _kinematic_robot(r0, flags):
    """Planted-feet kinematic stand-in started from a measured trace state: shift_body executes shift_targets
    exactly (feet fixed in the world, no slip), so the replay checks the re-centre's commands, not Gazebo's friction."""
    import math
    from types import SimpleNamespace
    from gurdy4_modes.state import Code, Result
    from gurdy4_walk.recentre import shift_targets
    kin, tcp = _kin(), URDFModel.from_xacro().point("claw_tcp")[:2]
    st = SimpleNamespace(x=r0["x"], y=r0["y"], yaw=r0["yaw"], q=_q(r0), moving=False)

    def shift_body(dx, dy, dyaw=0.0, dz=0.0):
        tg, fault = shift_targets(kin, st.q, (dx, dy), dyaw=dyaw, dz=dz)
        if fault:
            return Result(False, Code.WRONG_MODE, fault)
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        st.x, st.y, st.yaw, st.q = st.x + c * dx - s * dy, st.y + s * dx + c * dy, st.yaw + dyaw, tg
        return Result(True)
    robot = SimpleNamespace(state=lambda: SimpleNamespace(x=st.x, y=st.y, legs_moving=False), yaw=lambda: st.yaw,
                            object_xy=lambda: (r0["box_x"], r0["box_y"]), object_yaw=lambda: r0["box_yaw"],
                            tcp_body_xy=tuple(tcp), shift_body=shift_body)
    return st, SimpleNamespace(robot=robot, flags=flags)


@pytest.mark.parametrize("t0", (25.6,))
def test_replay_recentre_with_yaw_hold_ends_square_within_a_degree(t0):
    """From this trace's measured state at the start of the re-centre (25.6 s: body 2.8 deg off the box after the crouch),
    the palm-stop re-centre ends < 1 deg off the box yaw and < 3 mm off its centre within its 3 steps, every target inside
    the joint limits (planted feet: a kinematic replay of the commands, not Gazebo's friction)."""
    import math
    from gurdy4_modes.missions import Ctx, Recentre
    from gurdy4_walk.recentre import offset_body, wrap_mod90
    rows = _trace()
    r0 = _row(rows, t0)
    st, mm = _kinematic_robot(r0, {"claw_palm_stop": True, "claw_recentre": True})
    c = Ctx(mm=mm)
    step = Recentre()
    step.start(c)
    for _ in range(10):
        if step.done(c):
            break
    off = abs(math.degrees(wrap_mod90(r0["box_yaw"] - st.yaw)))
    e = offset_body((st.x, st.y), st.yaw, (r0["box_x"], r0["box_y"]), URDFModel.from_xacro().point("claw_tcp")[:2])
    assert off < 1.0, off
    assert math.hypot(*e) < 0.003 and step.n <= 3
    assert abs(math.degrees(wrap_mod90(r0["box_yaw"] - r0["yaw"]))) > 2.5          # it started 2.8 deg off


def test_from_the_slipped_state_the_recentre_refuses_instead_of_closing_off_square():
    """At 26.8 s the slipped feet had wound the legs up (hip yaw up to 0.244 rad, box 10.9 deg off square): the shift +
    rotation back needs hip_yaw_1 > 0.6 rad, so the re-centre fails the step (no close on an off-square box). From a
    fresh crouch the legs can turn the body +-21.5 deg (0.028 rad of hip yaw per degree)."""
    import math
    from gurdy4_modes.missions import Ctx, Recentre, StepFailed
    from gurdy4_walk.recentre import wrap_mod90
    r0 = _row(_trace(), 26.8)
    assert abs(math.degrees(wrap_mod90(r0["box_yaw"] - r0["yaw"]))) > 10.0
    st, mm = _kinematic_robot(r0, {"claw_palm_stop": True, "claw_recentre": True})
    c = Ctx(mm=mm)
    step = Recentre()
    step.start(c)
    with pytest.raises(StepFailed, match="outside"):
        for _ in range(10):
            if step.done(c):
                break


def test_without_the_palm_stop_the_recentre_is_unchanged():
    """claw_recentre alone keeps its old behaviour (translation only, no yaw hold)."""
    rows = _trace()
    st, mm = _kinematic_robot(_row(rows, 25.6), {"claw_recentre": True})
    from gurdy4_modes.missions import Ctx, Recentre
    c = Ctx(mm=mm)
    step = Recentre()
    step.start(c)
    y0 = st.yaw
    for _ in range(10):
        if step.done(c):
            break
    assert st.yaw == y0 and not step.hold_yaw


def test_mission_lowers_to_the_palm_after_the_recentre_only_with_the_flag():
    from types import SimpleNamespace
    from gurdy4_modes.missions import LowerToPalm, Recentre, claw_mission, Ctx
    def steps(flags):
        mm = SimpleNamespace(flags=flags)
        return [type(s).__name__ for s in claw_mission(Ctx(mm=mm), "box", (1.5, 0.0), (0.0, 0.0)).steps]
    on = steps({"claw_recentre": True, "claw_palm_stop": True})
    assert on.index("Recentre") + 1 == on.index("LowerToPalm") and on[on.index("LowerToPalm") + 1] == "PreCloseCheck"
    assert on[on.index("PreCloseCheck") + 1] == "ClawCmd"                 # INC-2026-11-30-03: the last check before it
    assert "LowerToPalm" not in steps({"claw_recentre": True})


# ------------------------------------------------------------------ the object-height guard (palm stop on by default)
def _mission_steps(flags, h):
    from types import SimpleNamespace
    from gurdy4_modes.missions import Ctx, claw_mission
    mm = SimpleNamespace(flags=flags, robot=SimpleNamespace(rcfg=apply_variants(RCFG, flags)))
    return Ctx(mm=mm), claw_mission(Ctx(mm=mm), "box", (1.5, 0.0), (0.0, 0.0), obj_height_m=h).steps


@pytest.mark.parametrize("h, ok", ((0.040, True), (0.0405, True), (0.050, False), (0.030, False), (None, False)))
def test_palm_stop_refuses_an_object_of_another_or_unknown_height(h, ok):
    """The palm-stop crouch fits the 40 mm box only: another height (or an unknown one) is refused before anything moves,
    with the reason; the check is the mission's first step."""
    from gurdy4_modes.missions import PalmStopCheck, StepFailed
    c, steps = _mission_steps({"claw_palm_stop": True, "claw_recentre": True}, h)
    assert isinstance(steps[0], PalmStopCheck)
    if ok:
        assert steps[0].start(c).ok
    else:
        with pytest.raises(StepFailed, match="refusing the palm-stop grasp") as e:
            steps[0].start(c)
        assert "40 mm" in str(e.value) and ("unknown" in str(e.value) if h is None else f"{h * 1000:.0f} mm" in str(e.value))


def test_without_the_palm_stop_there_is_no_height_check():
    from gurdy4_modes.missions import PalmStopCheck
    _, steps = _mission_steps({"claw_recentre": True}, None)
    assert not any(isinstance(s, PalmStopCheck) for s in steps)


def test_offline_mission_with_a_50_mm_box_is_refused_with_the_reason():
    """End to end on the numpy model with the default flags: the same mission with a 50 mm tall box fails on the
    ground before the takeoff, with the honest reason (never the wrong crouch)."""
    import copy
    from gurdy4_flight.mission_runs import load_tests, offline_backend, run_claw
    T = copy.deepcopy(load_tests())
    T["claw_mission"]["object"]["height_m"] = 0.050
    res = run_claw(offline_backend, T=T, extra_flags=dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True))
    ep = res["episodes"]["claw"]
    assert not res["pass"] and "refusing the palm-stop grasp" in ep["reason"] and "50 mm" in ep["reason"]
    assert ep["modes"] == []                                             # nothing moved: no takeoff


def test_gazebo_scripts_follow_the_effective_flag():
    """The Gazebo fingers must match the logic: mission_inside.sh and the GUI viewer read config/flags.yaml."""
    inside = (ROOT / "scripts/mission_inside.sh").read_text()
    view = (ROOT / "scripts/view_claw_mission.sh").read_text()
    assert "config/flags.yaml" in inside and 'ARGS="$ARGS claw_palm_stop:=true"' in inside
    assert "config/flags.yaml" in view and "claw_palm_stop:=$PALM" in view and "claw_recentre" in view


# ------------------------------------------------------------------ INC-2026-11-30-01: the viewing run left no trace
def test_viewer_keeps_its_summary_and_trace_and_honours_dry(tmp_path):
    import os
    import subprocess
    view = (ROOT / "scripts/view_claw_mission.sh").read_text()
    assert "/tmp/view" not in view and '--out "$VIEW_OUT"' in view and 'VIEW_OUT="$OUT_REL"' in view
    assert view.index('if [ "${DRY:-0}" = "1" ]') < view.index("gurdy4_gpu_lock")     # DRY before any lock / Docker
    out = tmp_path / "view_dry"
    p = subprocess.run(["bash", str(ROOT / "scripts/view_claw_mission.sh")], cwd=ROOT, capture_output=True, text=True,
                       env={**os.environ, "DRY": "1", "OUT_DIR": str(out)}, timeout=600)
    assert p.returncode == 0, p.stdout + p.stderr
    assert (out / "summary.json").exists() and (out / "trace_claw.csv").exists() and "LOCK" not in p.stdout


def test_trace_logs_the_sim_clock_next_to_the_loop_clock():
    """The mission loop ticks a nominal 0.05 s; sim_t is the simulator's clock, logged to measure any drift."""
    from types import SimpleNamespace
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight/test"))
    from test_ros_robot_logic import CFG, FLAGS, FakeSession  # noqa: E402
    from gurdy4_flight.ros_robot import RosRobot
    from gurdy4_modes.mock import MockWorld
    s = FakeSession()
    r = RosRobot(s, CFG, FLAGS, RCFG, MockWorld(), (0.0, 0.0))
    s.t = 12.34
    assert r.trace_extra()["sim_t"] == pytest.approx(12.34)
