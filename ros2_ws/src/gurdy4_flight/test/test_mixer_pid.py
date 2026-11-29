"""Unit tests for the motor mixer (a) and the cascaded position -> velocity loop on a 1-D vertical mass model (b).

Pure Python (numpy + pyyaml + xacro), no ROS / Gazebo. Gains come from config/flight.yaml, physics numbers from
robot.yaml. The 1-D model uses the REAL VelocityController + PositionLoop + Mixer: the body stays level (R = I,
w = 0), so only the collective matters: m z'' = sum(f) - m g - c v, with a first-order motor lag, a floor at
z = 0 and an optional tether that pins the robot to the floor.
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight.control import Mixer, PositionLoop, VelocityController, load_gains  # noqa: E402
from gurdy4_flight.quad_model import G, make_params  # noqa: E402
from gurdy4_core.robot import budget, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, expand_xacro  # noqa: E402

CFG = load_robot()
R = CFG["rotors"]
N = R["count"]
W = budget(CFG).mass_kg * G                         # robot weight from robot.yaml (no payload)
VG, PG = load_gains()
P = make_params("land", robot_cfg=CFG, model=URDFModel.from_xacro())


def geometric_rotors():
    """Rotor positions straight from robot.yaml (radius_from_centre, angles_deg), body centre = origin."""
    a = np.radians(R["angles_deg"])
    r = R["radius_from_centre"]
    return np.column_stack([r * np.cos(a), r * np.sin(a), np.zeros(N)])


def mixer(pos=None):
    return Mixer(geometric_rotors() if pos is None else pos, np.array(R["directions"], float), R["moment_constant"])


# ====================================================================== (a) mixer
def test_hover_thrust_per_motor_is_weight_over_n():
    f = mixer().mix(W, (0.0, 0.0, 0.0), R["max_thrust_n"])
    assert f == pytest.approx(np.full(N, W / N), rel=1e-12)


def test_hover_with_urdf_com_offset_sums_to_weight_and_stays_close():
    """With rotor positions relative to the real (URDF) CoM the split is no longer exactly equal, but the sum is the
    weight and no motor is more than 3 % off weight/N (the CoM is close to the rotor centre)."""
    mg = P.mass * G
    f = Mixer(P.rotor_pos, P.rotor_dir, P.km).mix(mg, (0.0, 0.0, 0.0), R["max_thrust_n"])
    assert f.sum() == pytest.approx(mg, rel=1e-12)
    assert np.max(np.abs(f / (mg / N) - 1.0)) < 0.03


def test_mixer_layout_matches_robot_yaml():
    pos = geometric_rotors()
    # rotor 0 front-left, 1 back-left, 2 back-right, 3 front-right (X configuration); diagonals spin the same way
    assert [np.sign(pos[i, 0]) for i in range(4)] == [1, -1, -1, 1]
    assert [np.sign(pos[i, 1]) for i in range(4)] == [1, 1, -1, -1]
    d = R["directions"]
    assert d[0] == d[2] and d[1] == d[3] and d[0] == -d[1]


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_torque_command_signs_per_motor(axis):
    """Body frame x forward, y left, z up. +roll (tau_x) = left side up -> left motors (y > 0) speed up;
    +pitch (tau_y) = nose down -> back motors (x < 0) speed up; +yaw (tau_z, CCW seen from above) -> the CW motors
    (direction -1) speed up, because a CCW prop's reaction torque on the body is CW."""
    mx = mixer()
    pos = geometric_rotors()
    tau = [0.0, 0.0, 0.0]
    tau[axis] = 0.3 if axis < 2 else 0.05
    df = mx.mix(W, tau, R["max_thrust_n"]) - W / N
    expected_up = {0: pos[:, 1] > 0, 1: pos[:, 0] < 0, 2: np.array(R["directions"]) < 0}[axis]
    assert np.all(df[expected_up] > 1e-6) and np.all(df[~expected_up] < -1e-6), df
    assert df.sum() == pytest.approx(0.0, abs=1e-9)              # a pure torque does not change the collective


def test_mixer_torques_match_the_physics_model():
    """The mixer inverts exactly the torque formula QuadModel.step integrates (r x f, -dir k_m f)."""
    mx = Mixer(P.rotor_pos, P.rotor_dir, P.km)
    u = np.array([P.mass * G, 0.12, -0.08, 0.02])
    f = mx.mix(u[0], u[1:], R["max_thrust_n"])
    tau = sum(np.cross(P.rotor_pos[i], [0.0, 0.0, f[i]]) for i in range(N))
    tau[2] += float(np.sum(-P.rotor_dir * P.km * f))
    assert [f.sum(), *tau] == pytest.approx(u, abs=1e-9)


def test_gazebo_rotor_directions_match_the_mixer():
    """Same spin directions in the motor models (turningDirection), the velocity plugin (direction) and the mixer."""
    root = ET.fromstring(expand_xacro(gazebo="true"))
    turn = {p.findtext("jointName"): p.findtext("turningDirection") for p in root.iter("plugin")
            if p.get("name", "").endswith("MulticopterMotorModel")}
    vel = [p for p in root.iter("plugin") if p.get("name", "").endswith("MulticopterVelocityControl")][0]
    vdir = {r.findtext("jointName"): float(r.findtext("direction")) for r in vel.iter("rotor")}
    for i, d in enumerate(R["directions"]):
        j = f"rotor_{i}_joint"
        assert turn[j] == ("ccw" if d > 0 else "cw") and vdir[j] == d


def test_mixer_output_never_exceeds_max_thrust_and_keeps_attitude_first():
    """Saturation: every motor stays in [0, f_max]; with roll + yaw over capacity the yaw is given up first."""
    mx = mixer()
    fmax = R["max_thrust_n"]
    rng = np.random.default_rng(0)
    for _ in range(500):
        T = rng.uniform(0, 1.2 * N * fmax)
        tau = rng.uniform(-3, 3, 3) * np.array([1, 1, 0.1])
        f = mx.mix(T, tau, fmax)
        assert np.all(f >= -1e-9) and np.all(f <= fmax + 1e-9) and np.all(np.isfinite(f))
    f = mx.mix(N * fmax * 0.9, (0.5, 0.0, 0.3), fmax)              # near full throttle, strong roll + yaw
    u = mx.A @ f
    assert u[1] == pytest.approx(0.5, rel=0.02) and abs(u[3]) < 0.3  # roll kept, yaw cut


# ====================================================================== (b) cascaded loop, 1-D vertical
class Vert1D:
    """Level body on a vertical rail. Uses the real controller classes; returns logs."""

    def __init__(self, f_max=None, dt=0.002, ctrl_div=2, lag=True, drag=0.25, noise_v=0.0, seed=0):
        self.vc = VelocityController(P, VG)
        self.pl = PositionLoop(PG)
        self.vc.enable(True)
        self.f_max = R["max_thrust_n"] if f_max is None else f_max
        self.dt, self.div, self.lag, self.drag = dt, ctrl_div, lag, drag
        self.z, self.v, self.T, self.f = 0.0, 0.0, 0.0, np.zeros(N)
        self.rng, self.noise_v = np.random.default_rng(seed), noise_v
        self.pinned = False
        self.k, self.t = 0, 0.0
        self.log = {"t": [], "z": [], "v": [], "T": [], "fmax_seen": [], "i": []}

    def run(self, z_sp, seconds):
        R_ = np.eye(3)
        for _ in range(int(round(seconds / self.dt))):
            if self.k % self.div == 0:
                vz = self.v + (self.rng.normal(0, self.noise_v) if self.noise_v else 0.0)
                p = np.array([0.0, 0.0, self.z])
                vw, _ = self.pl.update(p, np.array([0.0, 0.0, z_sp]), self.dt * self.div)
                self.vc.command(0.0, 0.0, vw[2])
                self.f = self.vc.update((p, np.array([0.0, 0.0, vz]), R_, np.zeros(3)), self.dt * self.div, self.f_max)
            T_cmd = float(self.f.sum())
            self.T += (T_cmd - self.T) * min(1.0, self.dt / P.tau_up) if self.lag else T_cmd - self.T
            a = (self.T - P.mass * G - self.drag * self.v) / P.mass
            self.v += a * self.dt
            self.z += self.v * self.dt
            if self.z <= 0.0 or self.pinned:
                self.z, self.v = max(0.0, self.z) if not self.pinned else 0.0, max(0.0, self.v) if not self.pinned else 0.0
            self.t += self.dt
            self.k += 1
            L = self.log
            L["t"].append(self.t); L["z"].append(self.z); L["v"].append(self.v); L["T"].append(T_cmd)
            L["fmax_seen"].append(float(self.f.max())); L["i"].append(float(self.pl.i[2]))
        return self

    def arr(self, k):
        return np.array(self.log[k])


def zero_crossings(e):
    s = np.sign(e[np.abs(e) > 1e-3])
    return int(np.sum(s[1:] != s[:-1]))


@pytest.mark.parametrize("z_sp", [0.3, 1.0, 1.5])
def test_altitude_step_no_overshoot_no_oscillation(z_sp):
    m = Vert1D().run(z_sp, 12.0)
    z = m.arr("z")
    e = z - z_sp
    assert np.max(z) <= z_sp * 1.10 + 0.01                         # < 10 % overshoot
    assert zero_crossings(e[np.argmax(z >= 0.9 * z_sp):]) <= 2     # at most one overshoot + return: no ringing
    t = m.arr("t")
    assert np.all(np.abs(e[t > 0.5 * 12.0]) < 0.03)                # settled inside 3 cm in the second half
    assert np.max(m.arr("v")) <= PG.v_up + 0.05                    # climb-rate limit respected


def test_descent_step_respects_descent_rate_and_does_not_undershoot():
    m = Vert1D().run(1.0, 10.0)
    n0 = len(m.log["z"])
    m.run(0.3, 10.0)
    z, v = m.arr("z")[n0:], m.arr("v")[n0:]
    assert np.min(v) >= -(PG.v_down + 0.05)
    assert np.min(z) >= 0.3 - 0.03 and abs(z[-1] - 0.3) < 0.01


def test_no_runaway_long_hold_with_noise():
    """60 s at 1 m with the plugin's velocity noise: bounded error, integrator inside its clamp, finite output."""
    m = Vert1D(noise_v=0.03, seed=3).run(1.0, 60.0)
    z, t = m.arr("z"), m.arr("t")
    assert np.all(np.isfinite(z)) and np.all(np.isfinite(m.arr("T")))
    assert np.max(np.abs(z[t > 10] - 1.0)) < 0.05
    assert np.max(np.abs(m.arr("i"))) <= PG.i_max + 1e-12


def test_integrator_does_not_wind_up_while_pinned_on_the_ground():
    """Tethered on the floor for 10 s with a 1 m setpoint (motors at the acceleration limit), then released: the
    integrator stays empty (outside i_zone) and the release overshoots < 10 %."""
    m = Vert1D()
    m.pinned = True
    m.run(1.0, 10.0)
    assert abs(m.pl.i[2]) < 1e-12
    m.pinned = False
    n0 = len(m.log["z"])
    m.run(1.0, 10.0)
    assert np.max(m.arr("z")[n0:]) < 1.10


def test_collective_bounded_by_acceleration_limit():
    """The plugin limits the demanded acceleration: the collective never asks for more than m (g + a_max)."""
    m = Vert1D()
    m.pinned = True
    m.run(1.5, 3.0)
    assert np.max(m.arr("T")) <= P.mass * (G + VG.max_lin_acc[2]) * 1.0001


def test_output_saturates_at_max_thrust_when_motors_are_too_weak():
    """Motors that can only lift 90 % of the weight (e.g. a dead battery): every motor command is clipped at f_max,
    the busiest motor sits AT f_max, nothing goes NaN, and the robot stays on the floor. The mixer keeps the torque
    balance (stays level) and gives up collective (the saturation priority) instead of tipping over at full throttle.
    Reference = the controller's own split (the plugin's, about base_link, INC-2026-11-29-05); with the CoM over the
    rotor centre the sum is N x f_max to within 0.01 %."""
    fmax = 0.9 * P.mass * G / N
    m = Vert1D(f_max=fmax).run(1.0, 5.0)
    T, fs = m.arr("T"), m.arr("fmax_seen")
    assert np.all(fs <= fmax + 1e-9) and np.all(np.isfinite(T))
    assert fs[-1] == pytest.approx(fmax, rel=1e-9)
    f0 = Mixer(P.rotor_pos_base, P.rotor_dir, P.km).mix(P.mass * G, (0.0, 0.0, 0.0), 1e9)
    assert T[-1] == pytest.approx(fmax * f0.sum() / f0.max(), rel=1e-9)      # most collective with zero torque
    assert T[-1] > 0.96 * N * fmax
    assert np.max(m.arr("z")) == 0.0


def test_saturated_climb_recovers_without_overshoot():
    """Just enough thrust (110 % of the weight): a slow saturated climb, then capture without > 10 % overshoot."""
    m = Vert1D(f_max=1.1 * P.mass * G / N).run(1.0, 25.0)
    z = m.arr("z")
    assert np.max(m.arr("fmax_seen")) <= 1.1 * P.mass * G / N + 1e-9
    assert np.max(z) < 1.10 and abs(z[-1] - 1.0) < 0.03
