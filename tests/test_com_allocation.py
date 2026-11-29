"""CoM over the thrust centre (INC-2026-11-29-05).

The Gazebo multicopter plugin (comLinkName base_link) allocates thrust about base_link. With the CoM 2.68 mm ahead of
it (front sensors; the battery at the body centre) equal thrusts pitched the body; the P-only attitude loop held a tilt,
i.e. a +x force that scales with thrust, carried by the flight node's velocity integrator. Gazebo vision run
20261129_111700: the takeoff climb drifted +104 mm with a zero command and left vi_x = -0.142 m/s (vi_y -0.002); the
descent swung -29 / +11 mm about the target and touched down +11.1 mm past it.

Fix: the battery sits 17.0 mm aft (robot.yaml), so the CoM is over the rotor centre, and the offline mixer uses the
plugin's split (rotor positions about base_link). The old geometry is emulated here by moving the CoM 2.68 mm forward
in the model parameters (the same physics as the old battery placement)."""
import dataclasses
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_flight.control import Mixer, VelocityController  # noqa: E402
from gurdy4_flight.numpy_robot import NumpyRobot  # noqa: E402
from gurdy4_flight.quad_model import make_params  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402
from gurdy4_modes.state import Mode  # noqa: E402

CFG, FLAGS, RCFG = load_all(flight_enabled=True)
OLD_COM_X = 0.002676                                         # m ahead of base_link, battery at the body centre


def q_of(pose):
    return {f"{j}_{i}": v for i in range(4) for j, v in zip(("hip_yaw", "hip_pitch", "knee"), RCFG["legs"]["poses"][pose])}


@pytest.mark.parametrize("pose", ("stand", "land", "crouch"))
def test_the_com_is_over_the_thrust_centre_in_every_leg_pose(pose):
    c = URDFModel.from_xacro().com(q_of(pose))
    assert abs(c[0]) < 1e-4 and abs(c[1]) < 1e-9, c


def test_the_battery_placement_is_what_balances_it():
    rc = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml").read_text())
    b = rc["components"]["battery"]
    m = URDFModel.from_xacro()
    assert b["xyz"][0] == pytest.approx(-OLD_COM_X * m.total_mass() / b["mass"], abs=2e-4)   # -17.0 mm


def test_with_the_payload_the_com_stays_over_the_thrust_centre():
    P = make_params("land", payload_kg=0.08, robot_cfg=RCFG)
    assert np.hypot(*P.com_base[:2]) < 2e-4


def test_the_offline_mixer_uses_the_plugins_split_about_base_link():
    P = make_params("land", robot_cfg=RCFG)
    vc = VelocityController(P)
    ref = Mixer(P.rotor_pos + P.com_base, P.rotor_dir, P.km)
    assert np.allclose(vc.mixer.A, ref.A)


def old_geometry(P, dx=OLD_COM_X):
    d = np.array([dx, 0.0, 0.0])
    return dataclasses.replace(P, rotor_pos=P.rotor_pos - d, feet=P.feet - d, claw_tcp=P.claw_tcp - d,
                               com_base=P.com_base + d)


def fly(old=False):
    r = NumpyRobot(RCFG, CFG, FLAGS, world=MockWorld(), x=0.0, y=0.0)
    if old:
        P = old_geometry(r.P0)
        r.P0, r.m.P, r.vc = P, P, VelocityController(P, r.vg)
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


def test_old_geometry_with_the_plugins_split_reproduces_the_gazebo_drift_bias_and_landing_swing():
    x0, vi, xs = fly(old=True)
    assert 0.07 < x0 < 0.13                                   # Gazebo: +0.104 m during the climb
    assert -0.17 < vi[0] < -0.11 and abs(vi[1]) < 0.01        # Gazebo: -0.142 / -0.002 m/s
    assert xs.min() < -0.004 and xs[-1] > 0.006               # Gazebo: -29 mm, then touchdown +11.1 mm past the target


def test_balanced_robot_has_no_drift_bias_or_swing():
    x0, vi, xs = fly()
    assert abs(x0) < 0.002 and np.all(np.abs(vi[:2]) < 0.01) and np.abs(xs).max() < 0.002, (x0, vi, np.abs(xs).max())
