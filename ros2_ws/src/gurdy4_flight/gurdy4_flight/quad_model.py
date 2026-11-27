"""Minimal rigid-body quadrotor model for offline flight-control prototyping (numpy only; no ROS / Gazebo).

Mass, CoM and inertia come from the URDF (gurdy4_core.urdf_model.composite) for the chosen leg pose, with the payload
as a point mass at the claw TCP. Rotor positions, the thrust constant (k_f = max thrust / w_max^2, the same as the
Gazebo motor model), the moment constant and the motor time constants come from robot.yaml.

Physics (world frame z up, state = CoM position / velocity, body rotation R, body rates w, rotor speeds):
  * thrust f_i = k_f w_i^2 along body z; yaw reaction torque -dir_i * k_m * f_i;
  * first-order motor lag (time_constant_up / down), w_i <= w_max(V);
  * drag: linear (rotor induced drag) + quadratic (body), against the air-relative velocity (wind and gusts);
  * ground: each foot is a spring-damper point (leg compliance) with viscous-Coulomb friction; contact flags per foot;
  * battery: 6S pack, open-circuit voltage linear in state of charge (estimate), internal resistance R; the loaded voltage
    scales the reachable rotor speed (w_max ~ V / 24 V, the test voltage of the thrust table), so a sagging pack
    lowers the thrust ceiling. Electrical power comes from the measured thrust/power table (same as the budget).
Estimated constants (no measurement yet) are marked `est.`.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gurdy4_core.robot import load_robot, rotor_power_w  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, leg_q  # noqa: E402

G = 9.81
RHO = 1.2


@dataclass
class QuadParams:
    mass: float
    J: np.ndarray                      # 3x3 about the CoM
    rotor_pos: np.ndarray              # 4x3, body frame, relative to the CoM
    rotor_dir: np.ndarray              # +1 CCW seen from above
    feet: np.ndarray                   # 4x3, body frame, relative to the CoM (foot sphere centres)
    foot_radius: float
    claw_tcp: np.ndarray               # body frame, relative to the CoM
    kf: float
    km: float
    w_max: float                       # rad/s at the table test voltage
    tau_up: float
    tau_down: float
    guard_factor: float
    robot_cfg: dict = field(repr=False, default_factory=dict)
    lin_drag: float = 0.25             # N/(m/s), rotor induced drag (est.)
    cda: float = 0.04                  # m^2, body drag area (est.)
    ang_drag: float = 0.002            # N.m/(rad/s) (est.)
    k_foot: float = 4000.0             # N/m per foot, leg compliance (est.)
    c_foot: float = 40.0               # N.s/m per foot (est.)
    mu: float = 0.8
    cells: int = 6
    v_full: float = 4.2                # V per cell at 100 %
    v_empty: float = 3.5               # V per cell at 0 % (linear OCV: est.)
    r_int: float = 0.12                # ohm pack (est. for a 6S 1500 mAh)
    battery_wh: float = 33.3
    avionics_w: float = 9.0
    v_test: float = 24.0               # thrust table voltage

    @property
    def hover_thrust(self):
        return self.mass * G


def make_params(leg_pose="land", payload_kg=0.0, robot_cfg=None, model=None) -> QuadParams:
    cfg = robot_cfg or load_robot()
    model = model or URDFModel.from_xacro()
    q = leg_q(cfg["legs"]["poses"][leg_pose], cfg["legs"]["count"])
    tcp = model.point("claw_tcp", q)
    extra = [(payload_kg, tcp)] if payload_kg > 0 else []
    M, com, J = model.composite(q, extra=extra)
    r = cfg["rotors"]
    rp = np.array([model.point(f"rotor_{i}", q) for i in range(r["count"])]) - com
    feet = np.array([model.point(f"foot_{i}", q) for i in range(cfg["legs"]["count"])]) - com
    return QuadParams(
        mass=M, J=J, rotor_pos=rp, rotor_dir=np.array(r["directions"], float), feet=feet,
        foot_radius=cfg["legs"]["foot_radius"], claw_tcp=tcp - com,
        kf=r["max_thrust_n"] / r["max_rot_velocity"] ** 2, km=r["moment_constant"], w_max=r["max_rot_velocity"],
        tau_up=r["time_constant_up"], tau_down=r["time_constant_down"], guard_factor=r["guard_thrust_factor"],
        robot_cfg=cfg, battery_wh=cfg["power"]["battery_wh"], avionics_w=cfg["power"]["avionics_w"])


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _expm_so3(w, dt):
    th = np.linalg.norm(w) * dt
    if th < 1e-12:
        return np.eye(3)
    K = _skew(w / np.linalg.norm(w))
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


class QuadModel:
    def __init__(self, P: QuadParams, p0=(0.0, 0.0, None), yaw0=0.0, soc0=1.0):
        self.P = P
        self.t = 0.0
        self.R = np.array([[math.cos(yaw0), -math.sin(yaw0), 0], [math.sin(yaw0), math.cos(yaw0), 0], [0, 0, 1]])
        z0 = p0[2] if p0[2] is not None else -min(P.feet[:, 2]) + P.foot_radius   # standing on the floor
        self.p = np.array([p0[0], p0[1], z0], float)
        self.v = np.zeros(3)
        self.w = np.zeros(3)
        self.rotor_w = np.zeros(4)
        self.soc = soc0
        self.energy_j = 0.0
        self.wind = np.zeros(3)
        self.ext_force = np.zeros(3)
        self.contacts = np.zeros(4, bool)
        self.v_loaded = self.v_oc()
        self.power_w = 0.0
        self.first_contact_vz: float | None = None
        self._was_airborne = False

    # ---------------------------------------------------------------- battery
    def v_oc(self):
        P = self.P
        return P.cells * (P.v_empty + (P.v_full - P.v_empty) * max(0.0, min(1.0, self.soc)))

    def w_max_now(self):
        return self.P.w_max * min(1.0, self.v_loaded / self.P.v_test)

    def thrust_max_now(self):
        return self.P.kf * self.w_max_now() ** 2

    # ---------------------------------------------------------------- queries
    def euler(self):
        R = self.R
        return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1, min(1, R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))

    def feet_world(self):
        return self.p + self.P.feet @ self.R.T

    def feet_height(self):
        return float(min(self.feet_world()[:, 2])) - self.P.foot_radius

    def tilt_deg(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, self.R[2, 2]))))

    # ---------------------------------------------------------------- step
    def step(self, dt, rotor_cmd_thrust):
        """rotor_cmd_thrust: 4 commanded thrusts (N); converted to speed commands and lagged."""
        P = self.P
        wm = self.w_max_now()
        w_cmd = np.sqrt(np.clip(np.asarray(rotor_cmd_thrust, float), 0, None) / P.kf)
        w_cmd = np.minimum(w_cmd, wm)
        tau = np.where(w_cmd > self.rotor_w, P.tau_up, P.tau_down)
        self.rotor_w += (w_cmd - self.rotor_w) * np.minimum(1.0, dt / tau)
        f = P.kf * self.rotor_w ** 2

        # forces (world) and torques (body)
        F = np.array([0.0, 0.0, -P.mass * G]) + self.R @ np.array([0.0, 0.0, f.sum()]) + self.ext_force
        vrel = self.v - self.wind
        F += -P.lin_drag * vrel - 0.5 * RHO * P.cda * np.linalg.norm(vrel) * vrel
        tau_b = np.zeros(3)
        for i in range(4):
            tau_b += np.cross(P.rotor_pos[i], [0.0, 0.0, f[i]])
        tau_b[2] += float(np.sum(-P.rotor_dir * P.km * f))
        tau_b += -P.ang_drag * self.w

        # ground contact at the feet
        self.contacts[:] = False
        Rt = self.R.T
        for i in range(4):
            r = P.feet[i]
            pw = self.p + self.R @ r
            pen = P.foot_radius - pw[2]
            if pen > 0:
                vf = self.v + self.R @ np.cross(self.w, r)
                fn = max(0.0, P.k_foot * pen - P.c_foot * vf[2])
                vt = np.array([vf[0], vf[1], 0.0])
                ft = -P.c_foot * 5.0 * vt
                n = np.linalg.norm(ft)
                if n > P.mu * fn and n > 0:
                    ft *= P.mu * fn / n
                fc = ft + np.array([0.0, 0.0, fn])
                F += fc
                tau_b += np.cross(r, Rt @ fc)
                self.contacts[i] = True
        if self.contacts.any() and self._was_airborne and self.first_contact_vz is None:
            self.first_contact_vz = float(self.v[2])
        if not self.contacts.any() and self.p[2] > 0.25:
            self._was_airborne = True

        # integrate (semi-implicit Euler)
        self.v += F / P.mass * dt
        self.p += self.v * dt
        wdot = np.linalg.solve(P.J, tau_b - np.cross(self.w, P.J @ self.w))
        self.w += wdot * dt
        self.R = self.R @ _expm_so3(self.w, dt)
        if int(self.t / dt) % 200 == 0:
            u, _, vt_ = np.linalg.svd(self.R)
            self.R = u @ vt_

        # battery
        per_rotor_g = f / G * 1000.0
        # f is the useful (derated) thrust, as in the budget: rotor_power_w adds the guard loss itself
        pw_e = sum(rotor_power_w(g, P.robot_cfg) if g > 1.0 else 0.0 for g in per_rotor_g) + P.avionics_w
        self.power_w = pw_e
        i_load = pw_e / max(1.0, self.v_loaded)
        self.v_loaded = self.v_oc() - i_load * P.r_int
        self.energy_j += pw_e * dt
        self.soc = max(0.0, self.soc - pw_e * dt / (P.battery_wh * 3600.0))
        self.t += dt
        return f
