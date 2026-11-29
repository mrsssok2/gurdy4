"""The landing slide (INC-2026-11-29-05): the Gazebo multicopter plugin allocates thrust about base_link while the
robot's CoM sits 2.7 mm ahead of it (land pose). Equal thrusts then pitch the body; the P-only attitude loop leaves a
tilt, i.e. a +x force that scales with thrust, which the flight node's velocity integrator carries as a bias.

Gazebo vision run 20261129_111700 (trace, flight-layer columns): the takeoff climb drifted the body +104 mm with a zero
command and left vi_x = -0.142 m/s (vi_y -0.002); the descent swung -29 / +11 mm about the target and touched down
+11.1 mm past it. The numpy model with the offline mixer (true-CoM geometry) shows none of it; with the plugin's
allocation it reproduces the signature (no tuning)."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_flight.control import Mixer  # noqa: E402
from gurdy4_flight.numpy_robot import NumpyRobot  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402

CFG, FLAGS, RCFG = load_all(flight_enabled=True)


def land_com():
    land = RCFG["legs"]["poses"]["land"]
    q = {f"{j}_{i}": v for i in range(4) for j, v in zip(("hip_yaw", "hip_pitch", "knee"), land)}
    return URDFModel.from_xacro().com(q)


def fly(plugin_allocation):
    r = NumpyRobot(RCFG, CFG, FLAGS, world=MockWorld(), x=0.0, y=0.0)
    if plugin_allocation:                                     # rotor positions about base_link, as the plugin uses them
        P = r.P0
        r.vc.mixer = Mixer(P.rotor_pos + land_com(), P.rotor_dir, P.km)
    mm = ModeManager(r, MockWorld(), CFG, FLAGS, RCFG)
    mm.run(1.5)
    assert mm.takeoff(0.6)
    assert mm.run(25, until=lambda m: m.mode == Mode.FLYING)
    mm.run(6.0)
    x0, vi = float(r.m.p[0]), r.vi.copy()
    assert mm.land(x0, 0.0)
    xs = []
    while mm.mode != Mode.STANDING and len(xs) < 800:
        mm.run(0.05)
        xs.append(float(r.m.p[0]) - x0)
    return x0, vi, np.array(xs)


def test_the_com_is_ahead_of_base_link_and_on_the_centre_line():
    c = land_com()
    assert c[0] == pytest.approx(0.00268, abs=2e-4) and abs(c[1]) < 1e-9


def test_plugin_allocation_reproduces_the_gazebo_takeoff_drift_bias_and_landing_swing():
    x0, vi, xs = fly(plugin_allocation=True)
    assert 0.07 < x0 < 0.13                                   # Gazebo: +0.104 m during the climb
    assert -0.17 < vi[0] < -0.11 and abs(vi[1]) < 0.01        # Gazebo: -0.142 / -0.002 m/s
    assert xs.min() < -0.004 and xs[-1] > 0.006               # Gazebo: -29 mm, then touchdown +11.1 mm past the target


def test_true_com_mixer_has_no_drift_bias_or_swing():
    x0, vi, xs = fly(plugin_allocation=False)
    assert abs(x0) < 0.002 and np.all(np.abs(vi) < 0.01) and np.abs(xs).max() < 0.002
