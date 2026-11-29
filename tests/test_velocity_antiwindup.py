"""Velocity-integrator anti-windup + the settle gate before a landing (INC-2026-11-29-06).

Gazebo claw held-out v2 on the balanced robot: the flight node's integrator (cmd + vi is sent; the plugin clamps each
heading axis at <maximumLinearVelocity> 0.8 m/s and the acceleration at 2 m/s^2) wound up to 0.43-0.45 m/s on "fly to"
and still held ~0.2 m/s when the land-over started 76-78 mm out; the body moved AWAY first (117-123 mm) and touched down
17.7 / 20.8 mm off the box. The trace excerpts are tests/data/heldout_v2_*_flyto_land.csv (held-out v2 is spent: used
as dev data now).

What is tested here: the old law reproduces the logged integrator (the replay is faithful); the anti-windup detects the
plugin's clip on the logged cruise; the unit behaviour; the settle gate (offline). NOT shown offline: the closed-loop
size of the Gazebo windup (the numpy model's vi at the land-over start stays < 0.01 m/s under both laws)."""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_flight.control import load_gains, vel_integrator_step  # noqa: E402
from gurdy4_modes.state import total_mass  # noqa: E402

RC = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml").read_text())
VG = load_gains()[0]
SP = RC["speeds"]
VMAX = (SP["fly_mps"], SP["fly_mps"], SP["climb_mps"])
M = total_mass(RC)


def rows(run):
    R = list(csv.DictReader(open(ROOT / f"tests/data/heldout_v2_{run}_flyto_land.csv")))
    f = lambda r, k: float(r[k]) if r[k] else 0.0  # noqa: E731
    return R, f


def step(vi, cmd, v, yaw, dt=0.05, mass=M):
    return vel_integrator_step(vi, cmd, v, dt, yaw, VG.velocity, mass, VG.max_lin_acc, VMAX)


@pytest.mark.parametrize("run", ("20261129_121723", "20261129_112150"))
def test_old_law_replay_reproduces_the_logged_integrator_at_the_land_over_start(run):
    R, f = rows(run)
    vi = np.array([f(R[0], "vi_x"), f(R[0], "vi_y"), f(R[0], "vi_z")])
    for a, b in zip(R, R[1:]):
        if a["tw_on"] == "1" and int(a["feet_contact"]) == 0:
            cmd = np.array([f(a, "cmd_vx"), f(a, "cmd_vy"), f(a, "cmd_vz")])
            v = np.array([f(a, "v_x"), f(a, "v_y"), f(a, "vz")])
            vi = np.clip(vi + 1.5 * (cmd - v) * (f(b, "t") - f(a, "t")), -0.5, 0.5)
        if b["mode"] == "landing":
            assert np.abs(vi[:2] - [f(b, "vi_x"), f(b, "vi_y")]).max() < 0.01
            return
    raise AssertionError("no landing in the excerpt")


def test_the_logged_cruise_is_clipped_by_the_plugin_so_anti_windup_freezes_there():
    """121723, 11.0-11.8 s: cmd (+0.716, -0.36) + vi (+0.35) was sent, beyond the 0.8 m/s clamp: the old law charged
    vi there; the anti-windup must flag every one of those samples as clipped."""
    R, f = rows("20261129_121723")
    cruise = [r for r in R if 11.0 <= f(r, "t") <= 11.8]
    assert len(cruise) >= 15
    for r in cruise:
        vi = np.array([f(r, "vi_x"), f(r, "vi_y"), f(r, "vi_z")])
        _, _, sat = step(vi, [f(r, "cmd_vx"), f(r, "cmd_vy"), f(r, "cmd_vz")], [f(r, "v_x"), f(r, "v_y"), f(r, "vz")],
                         f(r, "yaw"))
        assert sat, f(r, "t")


def test_unit_freezes_while_clipped_and_integrates_when_free():
    vi = np.zeros(3)
    # sent 1.0 m/s > 0.8 clamp: no integration even with a large error
    out, drive, sat = step(vi + [0.2, 0, 0], [0.8, 0, 0], [0.5, 0, 0], 0.0)
    assert sat and np.allclose(out, [0.2, 0, 0]) and drive == pytest.approx(1.5 * 0.3)
    # acceleration clip: kv (0.6 - 0) / m = 4.5 * 0.6 / 1.476 = 1.83 < 2 -> free; 0.7 -> 2.13 >= 2 -> frozen
    out, _, sat = step(vi, [0.6, 0, 0], [0.0, 0, 0], 0.0)
    assert not sat and out[0] == pytest.approx(1.5 * 0.6 * 0.05)
    out, _, sat = step(vi, [0.7, 0, 0], [0.0, 0, 0], 0.0)
    assert sat and out[0] == 0.0
    # heading frame: facing +y, a world-y command is the heading x axis (the clamp is per heading axis)
    out, _, sat = step(vi, [0.0, 0.85, 0], [0.0, 0.85, 0], math.pi / 2)
    assert sat
    # z is independent: a clipped horizontal does not freeze a free vertical
    out, _, sat = step(vi, [0.9, 0, 0.1], [0.9, 0, 0.0], 0.0)
    assert sat and out[0] == 0.0 and out[2] == pytest.approx(1.5 * 0.1 * 0.05)
    # small hover error: integrates (payload / bias compensation still works) and drive is small
    out, drive, sat = step(vi, [0.0, 0, 0], [0.01, 0, 0], 0.0)
    assert not sat and out[0] < 0 and drive == pytest.approx(0.015)


def _land_mock(settle_ok_after=None, timeout_s=6.0):
    from gurdy4_modes.config import load_all
    from gurdy4_modes.manager import ModeManager
    from gurdy4_modes.missions import Ctx, Land
    from gurdy4_modes.mock import MockRobot, MockWorld
    from gurdy4_modes.state import Mode
    cfg, flags, rcfg = load_all(flight_enabled=True)
    cfg["landing"]["settle"]["timeout_s"] = timeout_s
    robot = MockRobot(rcfg, x=0.0, y=0.0)
    mm = ModeManager(robot, MockWorld(), cfg, flags, rcfg)
    mm.run(1.5)
    assert mm.takeoff(0.6) and mm.run(20, until=lambda m: m.mode == Mode.FLYING)
    if settle_ok_after is not None:
        robot.flight_settled = lambda d: mm._t >= settle_ok_after
    c = Ctx(mm=mm)
    step_ = Land(0.10, 0.0)
    assert step_.start(c)
    return mm, robot, c, step_, Mode


def test_land_holds_over_the_point_until_settled_then_descends():
    mm, robot, c, st, Mode = _land_mock()
    assert mm.mode == Mode.FLYING and mm._pos_hold[:2] == (0.10, 0.0)      # hover first, do not descend yet
    t = 0.0
    while not st.done(c):
        mm.run(0.05); t += 0.05
        if mm.mode == Mode.FLYING:
            assert robot.s.z > 0.5                                          # no descent before it is settled
        assert t < 30
    ev = [e[2] for e in mm.events if e[1] == "land"]
    assert ev and ev[0].startswith("settled over (0.100, 0.000)")
    assert math.hypot(robot.s.x - 0.10, robot.s.y) < 0.02


def test_land_waits_for_the_integrator_too_and_lands_anyway_after_the_timeout():
    mm, robot, c, st, Mode = _land_mock(settle_ok_after=1e9, timeout_s=3.0)
    t0 = mm._t
    while mm.mode == Mode.FLYING:
        st.done(c); mm.run(0.05)
        assert mm._t - t0 < 10
    assert mm._t - t0 >= 3.0
    assert any("not settled after 3 s: landing anyway" in e[2] for e in mm.events)
    while not st.done(c):
        mm.run(0.05)
    assert mm.mode == Mode.STANDING


def test_offline_claw_mission_lands_settled():
    from gurdy4_flight.mission_runs import offline_backend, run_claw
    res = run_claw(offline_backend, extra_flags=dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True))
    assert res["pass"]
    log = [l[1] for l in res["episodes"]["claw"]["log"]]
    assert res["episodes"]["claw"]["checks"]["landing_offset_over_object_m"]["value"] < 0.005
