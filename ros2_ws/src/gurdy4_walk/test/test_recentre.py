"""Re-centre after the crouch (flag claw_recentre): replays of the 3 held-out claw traces (tests/data/
claw_heldout_close_poses.csv = the measured joints / body pose / box pose just before each close)."""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))

from gurdy4_core.leg_load import LegKin  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_walk.recentre import FINGER_HALF_W, finger_overlap, offset_body, shift_targets  # noqa: E402

MODEL = URDFModel.from_xacro()
KIN = LegKin(MODEL)
TCP = MODEL.point("claw_tcp")[:2]
ROWS = {r["run"]: r for r in csv.DictReader(open(ROOT / "tests/data/claw_heldout_close_poses.csv"))}
J = ("hip_yaw", "hip_pitch", "knee")


def pose(r):
    q = [[float(r[f"{j}_{i}"]) for j in J] for i in range(4)]
    return q, (float(r["x"]), float(r["y"])), float(r["yaw"]), (float(r["box_x"]), float(r["box_y"]))


@pytest.mark.parametrize("run", sorted(ROWS))
def test_replay_recentre_is_feasible_and_gives_full_finger_overlap(run):
    q, rxy, yaw, bxy = pose(ROWS[run])
    e = offset_body(rxy, yaw, bxy, TCP)
    before = finger_overlap(e[0])
    tg, fault = shift_targets(KIN, q, e)
    assert not fault, fault
    for i in range(4):                                       # every foot stays where it is in the world
        assert np.linalg.norm(KIN.foot(i, tg[i]) - (KIN.foot(i, q[i]) - np.array([e[0], e[1], 0.0]))) < 1e-4
    after = offset_body(rxy + np.array([math.cos(yaw) * e[0] - math.sin(yaw) * e[1],
                                        math.sin(yaw) * e[0] + math.cos(yaw) * e[1]]), yaw, bxy, TCP)
    assert np.linalg.norm(after) < 1e-9
    assert finger_overlap(after[0]) == pytest.approx(2 * FINGER_HALF_W)      # full 20 mm
    if run == "20261128_051223":                             # the failed run: ~3 mm overlap before
        assert before < 0.004 and np.linalg.norm(e) > 0.030


def test_too_large_or_infeasible_shift_faults():
    q, *_ = pose(ROWS["20261128_051455"])
    _, fault = shift_targets(KIN, q, (0.06, 0.0))
    assert "mm >" in fault


def test_offset_frame_and_overlap_geometry():
    e = offset_body((1.0, 2.0), math.pi / 2, (1.0, 2.03))       # facing +y, object 3 cm ahead
    assert e == pytest.approx([0.03, 0.0], abs=1e-12)
    assert finger_overlap(0.0) == pytest.approx(0.020) and finger_overlap(0.0324) == pytest.approx(0.0026)


def _numpy_crouched(obj_dx=0.032, obj_dy=0.013, flags=None):
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))
    from gurdy4_flight.numpy_robot import GraspObject, NumpyRobot
    from gurdy4_modes.config import load_all
    from gurdy4_modes.manager import ModeManager
    from gurdy4_modes.mock import MockWorld
    cfg, f, rcfg = load_all(**(flags or dict(claw_recentre=True, claw_controller=True)))
    obj = GraspObject("box", obj_dx, obj_dy, 0.05, 0.04, 0.08)
    r = NumpyRobot(rcfg, cfg, f, world=MockWorld(), obj=obj)
    r.q = [list(rcfg["legs"]["poses"]["crouch"]) for _ in range(4)]
    r.q_cmd = [list(x) for x in r.q]
    mm = ModeManager(r, MockWorld(), cfg, f, rcfg)
    mm.run(1.0)
    return mm, r


def test_mission_step_recentres_the_held_out_run1_offset():
    from gurdy4_modes.missions import Ctx, Recentre
    mm, r = _numpy_crouched()
    ctx = Ctx(mm)
    st = Recentre()
    assert st.start(ctx)
    for _ in range(200):
        r.step(0.05)
        mm.tick(0.05)
        if st.done(ctx):
            break
    # offline the kinematic body move relaxes back ~5 mm against the foot contact model, so the 3 mm stop target is not
    # reached here; the requirement is the claw geometry: full finger overlap and well inside the 30 mm "seen" radius
    assert st.history[0] > 0.030 and st.history[-1] < 0.010 and st.n <= 3, st.history
    assert finger_overlap(st._err(ctx)[0]) == pytest.approx(0.020)


def test_claw_mission_has_the_step_only_with_the_flag():
    from gurdy4_modes.missions import Ctx, Recentre, claw_mission
    for on in (True, False):
        mm, r = _numpy_crouched(flags=dict(claw_recentre=on, claw_controller=True))
        m = claw_mission(Ctx(mm, claw=r.claw), "box", (0.0, 0.0), (1.0, 0.0))
        names = [type(s).__name__ for s in m.steps]
        assert ("Recentre" in names) is on
        if on:                                          # palm stop (default on): "lower to the palm" sits in between
            nxt = names[names.index("Recentre") + 1]
            assert names[names.index("Recentre") - 1] == "Legs" and nxt == ("LowerToPalm" if mm.flags.get("claw_palm_stop") else "ClawCmd")
    assert "claw_recentre" in (ROOT / "scripts/claw_mission_test.sh").read_text()
