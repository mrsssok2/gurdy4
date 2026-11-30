"""Flag vi_desaturate (default off; INC-2026-11-30-02): the velocity integrator's anti-windup still integrates on a
clipped axis group when that step REDUCES the clip. Without it vi_z froze at -0.106 on the land-over descent of the
viewing run 2026-11-30 (cmd -0.30 + vi = -0.406, the plugin's 0.4 m/s vertical clamp): the body came down at 0.38 m/s
and was still at 0.298 m/s 5 cm above the floor (limit 0.3). Offline only; NOT RUN in Gazebo."""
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
DESCENT = ROOT / "tests/data/view_run_20261130_120539_landover_descent.csv"


def step(vi, cmd, v, desat, yaw=0.0, dt=0.05):
    return vel_integrator_step(np.asarray(vi, float), cmd, v, dt, yaw, VG.velocity, M, VG.max_lin_acc, VMAX,
                               desaturate=desat)


def test_flag_default_on_and_sim_dt_off():
    """User decision 2026-11-30 after held-out v5: vi_desaturate ON by default (a documented DEFAULT_ON exception),
    sim_dt stays off."""
    f = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert f["vi_desaturate"] is True and f["sim_dt"] is False


def test_unit_unwinds_toward_the_clamp_but_never_winds_further():
    # the logged descent state: cmd -0.30, vi -0.106 (sent -0.406 > 0.4 clamp), body at -0.38
    vi0 = [0.0, 0.0, -0.106]
    off, _, _ = step(vi0, [0, 0, -0.30], [0, 0, -0.38], False)
    on, _, _ = step(vi0, [0, 0, -0.30], [0, 0, -0.38], True)
    assert off[2] == pytest.approx(-0.106)                                   # old: frozen
    assert on[2] == pytest.approx(-0.106 + 1.5 * 0.08 * 0.05)                # new: unwinds (error +0.08)
    # the same clip with the body FASTER than commanded would wind further: still frozen with the flag
    same, _, _ = step(vi0, [0, 0, -0.30], [0, 0, -0.20], True)
    assert same[2] == pytest.approx(-0.106)
    # horizontal: sent 1.0 > 0.8 with the body behind the command (old INC-06 wind-up direction): frozen either way
    for d in (False, True):
        h, _, sat = step([0.2, 0, 0], [0.8, 0, 0], [0.5, 0, 0], d)
        assert sat and h[0] == pytest.approx(0.2)
    # horizontal is unchanged by the flag (vertical only): a clipped horizontal stays frozen even when it would unwind
    for d in (False, True):
        h, _, sat = step([0.3, 0, 0], [0.6, 0, 0], [0.75, 0, 0], d)
        assert sat and h[0] == pytest.approx(0.3)


@pytest.mark.parametrize("run", ("20261129_121723", "20261129_112150"))
def test_the_old_fly_to_windup_is_not_reopened(run):
    """Held-out v2 traces (INC-2026-11-29-06): over the logged fly-to cruise the horizontal integrator with the flag is
    IDENTICAL to the anti-windup's (open-loop replay on the logged command and velocity). A first, horizontal version
    reached 0.43 / 0.53 m/s here (vs 0.38 / 0.16): the flag is vertical only."""
    R = list(csv.DictReader(open(ROOT / f"tests/data/heldout_v2_{run}_flyto_land.csv")))
    f = lambda r, k: float(r[k]) if r[k] else 0.0  # noqa: E731
    vi_off = vi_on = np.array([f(R[0], "vi_x"), f(R[0], "vi_y"), f(R[0], "vi_z")])
    peak_off = peak_on = 0.0
    for a, b in zip(R, R[1:]):
        if a["tw_on"] == "1" and int(a["feet_contact"]) == 0 and a["mode"] == "flying":
            cmd = [f(a, "cmd_vx"), f(a, "cmd_vy"), f(a, "cmd_vz")]
            v = [f(a, "v_x"), f(a, "v_y"), f(a, "vz")]
            dt = f(b, "t") - f(a, "t")
            vi_off, _, _ = step(vi_off, cmd, v, False, f(a, "yaw"), dt)
            vi_on, _, _ = step(vi_on, cmd, v, True, f(a, "yaw"), dt)
            peak_off, peak_on = max(peak_off, np.hypot(*vi_off[:2])), max(peak_on, np.hypot(*vi_on[:2]))
    assert peak_on == pytest.approx(peak_off, abs=1e-12) and np.allclose(vi_on[:2], vi_off[:2], atol=1e-12)


def _replay_descent(desat, k=2.75):
    """Closed loop on the viewing run's land-over descent: the manager's descent law (-0.30 above 15 cm, -0.12 below),
    the flight node's integrator (real function), and the plugin's vertical loop fitted on the same trace
    (dv/dt = 2.75 (sent - v), sent clamped to 0.4 m/s, |a| <= 2 m/s^2). Starts from the logged state when the descent
    command began. Returns (v at 5 cm, vi_z on reaching 15 cm, model check)."""
    R = [r for r in csv.DictReader(open(DESCENT))]
    i0 = next(i for i, r in enumerate(R) if r["mode"] == "landing" and float(r["cmd_vz"]) < -0.25)
    r0 = R[i0]
    z, v, vi = float(r0["z"]), float(r0["vz"]), np.array([0.0, 0.0, float(r0["vi_z"])])
    dt, v5, vi15 = 0.001, None, None
    acc = 0.0
    while z > 0.0:
        cmd = -0.30 if z > 0.15 else -0.12
        acc += dt
        if acc >= 0.05 - 1e-12:                                   # the flight node runs at 20 Hz
            vi, _, _ = step(vi, [0, 0, cmd], [0, 0, v], desat)
            acc = 0.0
        sent = max(-VMAX[2], min(VMAX[2], cmd + vi[2]))
        v += max(-2.0, min(2.0, k * (sent - v))) * dt
        z += v * dt
        if vi15 is None and z <= 0.15:
            vi15 = vi[2]
        if v5 is None and z <= 0.05:
            v5 = v
    return v5, vi15


def test_replay_of_the_landover_descent_old_law_reproduces_the_frozen_integrator():
    v5, vi15 = _replay_descent(False)
    R = list(csv.DictReader(open(DESCENT)))
    logged15 = min(R, key=lambda r: abs(float(r["z"]) - 0.15))
    assert vi15 == pytest.approx(float(logged15["vi_z"]), abs=0.01)         # frozen at the logged -0.106
    assert -0.32 < v5 < -0.24                                                # the model reads ~0.04 low (logged -0.298)


def test_replay_of_the_landover_descent_with_the_flag_unwinds_and_slows_the_touchdown():
    v5_off, _ = _replay_descent(False)
    v5_on, vi15_on = _replay_descent(True)
    assert abs(vi15_on) < 0.03                                                # unwound before the final approach
    assert abs(v5_on) < 0.22 and abs(v5_on) < abs(v5_off) - 0.05             # estimate ~0.17 m/s (model, not Gazebo)


@pytest.mark.parametrize("mission", ("claw", "mode_switch"))
def test_offline_missions_pass_with_the_flag(mission):
    from gurdy4_flight.mission_runs import offline_backend, run_claw, run_mode_switch
    if mission == "claw":
        res = run_claw(offline_backend, extra_flags=dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True,
                                                         vi_desaturate=True))
    else:
        res = run_mode_switch(offline_backend, extra_flags=dict(vi_desaturate=True))
    bad = {e: {k: v for k, v in ep["checks"].items() if not v["ok"]} for e, ep in res["episodes"].items()}
    assert res["pass"], bad
