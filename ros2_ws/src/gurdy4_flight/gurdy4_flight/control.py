"""Cascaded flight control: position -> velocity -> attitude -> rates -> motor mixing (numpy only).

Two layers, split exactly where Gazebo will split them:
  * VelocityController = what gz-sim's MulticopterVelocityControl plugin does (a Lee geometric controller):
      input  : a twist (linear velocity in the HEADING frame like the plugin's cmd_vel, or world; yaw rate) + enable;
      gains  : velocity_gain (N per m/s), attitude_gain (N.m per rad), angular_rate_gain (N.m per rad/s): the same
               three vectors as the plugin's <velocityGain> / <attitudeGain> / <angularRateGain>, assuming the plugin
               keeps rotors_simulator's normalisation (a_des = kv * e_v / m, alpha = J^-1 (kR e_R + kw e_w)).
               VERIFY against the installed gz-sim source on the first Gazebo day (plan S3);
      limits : max linear acceleration (the plugin's <maximumLinearAcceleration>), tilt limit, max angular rate.
  * PositionLoop = ours (gurdy4_flight node later): PI position -> twist, with indoor limits (max speed, climb and
    descent rates). The integral term matters: the plugin's velocity loop has no integrator and takes its mass from the
    model, so an unmodelled payload makes it sag (see test_payload_*).
  * Mixer: [T, tau_x, tau_y, tau_z] -> 4 rotor thrusts with saturation priority: keep roll / pitch, give up yaw first,
    then shift the collective, then clip.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

G = 9.81


@dataclass
class VelGains:
    velocity: tuple = (2.7, 2.7, 2.7)          # N/(m/s)
    attitude: tuple = (2.0, 3.0, 0.15)         # N.m/rad
    angular_rate: tuple = (0.4, 0.52, 0.18)    # N.m/(rad/s)
    max_lin_acc: tuple = (2.0, 2.0, 2.0)       # m/s^2
    max_tilt_deg: float = 25.0
    max_rate: float = 4.0                      # rad/s (roll / pitch command bound)


@dataclass
class PosGains:
    kp_xy: float = 1.0
    ki_xy: float = 0.1
    kp_z: float = 1.5
    ki_z: float = 0.5
    i_max: float = 0.5                          # m/s of integral authority
    i_zone: float = 0.2                         # m: integrate only within this of the setpoint
    i_steady_mps: float | None = None           # flag pos_integrator_steady (default off): ALSO integrate outside
                                                # i_zone while |v| < this (a steady offset, e.g. wind > i_zone)
    v_max_xy: float = 0.8                       # indoor cruise (robot.yaml speeds.fly_mps)
    v_up: float = 0.4                           # climb (speeds.climb_mps)
    v_down: float = 0.3
    kp_yaw: float = 1.0
    yaw_rate_max: float = 1.0


def vee(M):
    return np.array([M[2, 1], M[0, 2], M[1, 0]])


class Mixer:
    def __init__(self, rotor_pos, rotor_dir, km):
        self.A = np.vstack([np.ones(4), rotor_pos[:, 1], -rotor_pos[:, 0], -rotor_dir * km])
        self.Ainv = np.linalg.inv(self.A)
        # collective-only direction: +1 N of thrust with ZERO torque. Not (1,1,1,1)/4 when the CoM is off the rotor
        # centre; shifting all motors equally then adds a roll / pitch torque (bug found by test_mixer_pid saturation)
        self.e_T = self.Ainv @ np.array([1.0, 0.0, 0.0, 0.0])
        self.saturated = 0

    def _shift_range(self, f, f_max):
        """[lo, hi] of s such that 0 <= f + s e_T <= f_max (empty if lo > hi). e_T > 0 for any sane layout."""
        e = self.e_T
        return float(np.max(-f / e)), float(np.min((f_max - f) / e))

    def _fit(self, f, f_max):
        lo, hi = self._shift_range(f, f_max)
        if lo > hi + 1e-12:
            return None
        return f + min(max(0.0, lo), hi) * self.e_T            # the smallest collective change that fits

    def mix(self, T, tau, f_max):
        u = np.array([T, *tau])
        f = self.Ainv @ u
        if f.min() >= 0 and f.max() <= f_max:
            return f
        self.saturated += 1
        # 1. drop yaw torque; 2. shift the collective (zero-torque direction) so roll / pitch fit, then re-add as much
        # yaw as fits
        f_rp = self.Ainv @ np.array([T, tau[0], tau[1], 0.0])
        g = self._fit(f_rp, f_max)
        if g is not None:
            fy = self.Ainv @ np.array([0.0, 0.0, 0.0, u[3]])
            for s in (1.0, 0.5, 0.25):
                h = self._fit(f_rp + s * fy, f_max)
                if h is not None:
                    return np.clip(h, 0, f_max)
            return np.clip(g, 0, f_max)
        # 3. roll / pitch do not fit at any collective: scale them down (largest scale that fits, bisection)
        f_c = self.Ainv @ np.array([T, 0.0, 0.0, 0.0])
        f_t = f_rp - f_c
        lo_k, hi_k = 0.0, 1.0
        for _ in range(30):
            k = 0.5 * (lo_k + hi_k)
            lo_k, hi_k = (k, hi_k) if self._fit(f_c + k * f_t, f_max) is not None else (lo_k, k)
        g = self._fit(f_c + lo_k * f_t, f_max)
        return np.clip(g if g is not None else f_c, 0, f_max)


class VelocityController:
    """Lee geometric velocity controller (the Gazebo plugin's job). command() mirrors the plugin's twist + enable."""

    def __init__(self, P, gains: VelGains | None = None, mass_ctrl=None, frame="heading"):
        self.P, self.g = P, gains or VelGains()
        self.mass = P.mass if mass_ctrl is None else mass_ctrl      # the plugin uses the model mass at load time
        self.J = P.J
        # the plugin's thrust split: rotor positions about base_link (its comLinkName), NOT about the true CoM. With the
        # true-CoM geometry the offline model hid the Gazebo landing swing of INC-2026-11-29-05 (CoM 2.68 mm ahead).
        self.mixer = Mixer(getattr(P, "rotor_pos_base", P.rotor_pos), P.rotor_dir, P.km)
        self.frame = frame
        sp = (getattr(P, "robot_cfg", None) or {}).get("speeds")
        # the xacro sets <maximumLinearVelocity> = (fly, fly, climb) from robot.yaml: clamp the same here (the offline
        # model let cmd + vi through unclipped, so it could not show the integrator windup of INC-2026-11-29-06)
        self.max_lin_vel = (sp["fly_mps"], sp["fly_mps"], sp["climb_mps"]) if sp else None
        self.enabled = False
        self.v_cmd = np.zeros(3)
        self.yaw_rate_cmd = 0.0
        self.yaw_sp = None
        self.collective_scale = 1.0          # touchdown: hold / ramp down the collective (sequencer)

    def enable(self, on: bool):
        self.enabled = on
        if not on:
            self.yaw_sp = None

    def command(self, vx, vy, vz, yaw_rate=0.0):
        self.v_cmd = np.array([vx, vy, vz], float)
        self.yaw_rate_cmd = yaw_rate

    def update(self, st, dt, f_max):
        """st: (p, v, R, w) as measured (the plugin gets ground truth + optional noise). -> rotor thrusts (N)."""
        if not self.enabled:
            return np.zeros(4)
        p, v, R, w = st
        yaw = math.atan2(R[1, 0], R[0, 0])
        if self.yaw_sp is None:
            self.yaw_sp = yaw
        self.yaw_sp += self.yaw_rate_cmd * dt
        vc = self.v_cmd
        vmax = getattr(self, "max_lin_vel", None)
        if vmax is not None:                     # the plugin clamps the commanded twist per axis (<maximumLinearVelocity>)
            vc = np.clip(vc, -np.asarray(vmax), np.asarray(vmax))
        if self.frame == "heading":
            c, s = math.cos(yaw), math.sin(yaw)
            vc = np.array([c * vc[0] - s * vc[1], s * vc[0] + c * vc[1], vc[2]])
        kv = np.array(self.g.velocity)
        a = -kv * (v - vc) / self.mass
        a = np.clip(a, -np.array(self.g.max_lin_acc), np.array(self.g.max_lin_acc))
        Fd = self.mass * (a + np.array([0, 0, G]))
        Fd[2] = max(Fd[2], 0.1 * self.mass * G)
        tmax = math.tan(math.radians(self.g.max_tilt_deg))
        h = math.hypot(Fd[0], Fd[1])
        if h > Fd[2] * tmax:
            Fd[0] *= Fd[2] * tmax / h
            Fd[1] *= Fd[2] * tmax / h
        b3 = Fd / np.linalg.norm(Fd)
        b1c = np.array([math.cos(self.yaw_sp), math.sin(self.yaw_sp), 0.0])
        b2 = np.cross(b3, b1c)
        b2 /= np.linalg.norm(b2)
        Rd = np.column_stack([np.cross(b2, b3), b2, b3])
        T = float(Fd @ R[:, 2]) * self.collective_scale
        eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)
        w_des = np.array([0.0, 0.0, self.yaw_rate_cmd])
        ew = w - R.T @ Rd @ w_des
        tau = -np.array(self.g.attitude) * eR - np.array(self.g.angular_rate) * ew + np.cross(w, self.J @ w)
        return self.mixer.mix(T, tau, f_max)


def _excess(sent_h, v_h, kv, mass, vmax, amax):
    """Per heading axis: how far the plugin clips what is sent (velocity beyond vmax, m/s; acceleration beyond amax
    expressed as m/s of velocity error)."""
    ev = np.maximum(0.0, np.abs(sent_h) - vmax)
    ea = np.maximum(0.0, np.abs(np.asarray(kv, float) * (np.clip(sent_h, -vmax, vmax) - v_h) / mass) - amax) * mass / np.asarray(kv, float)
    return ev + ea


def vel_integrator_step(vi, cmd, v, dt, yaw, kv, mass, max_lin_acc, max_lin_vel, ki=1.5, lim=0.5, desaturate=False):
    """The flight node's velocity integrator (it sends cmd + vi to the plugin, whose velocity loop has no integrator)
    with ANTI-WINDUP (INC-2026-11-29-06): it does not integrate on an axis group while the plugin clips what is sent,
    i.e. the heading-frame velocity is beyond <maximumLinearVelocity> or the resulting acceleration kv (sent - v) / m
    is at <maximumLinearAcceleration>. Horizontal x / y freeze together (the clip is per heading axis, vi is in the
    world frame); z on its own. Without it vi reached 0.43-0.45 m/s on a 0.8 m/s "fly to" (Gazebo claw held-out v2 on
    the balanced robot) and still held ~0.2 m/s when the land-over started, which drove the body away from the target.

    desaturate (flag vi_desaturate, INC-2026-11-30-02): the clipped VERTICAL axis still integrates when that step REDUCES
    the clip (conditional integration), so a vi_z that pushed cmd + vi to the clamp can unwind. Vertical only: a
    horizontal version (x / y freeze together, vi is in the world frame) let the unclipped axis keep growing while the
    clipped one unwound and reopened the fly-to windup in the held-out v2 replays (0.53 vs 0.16 m/s); horizontal stays
    exactly as before. Without it vi_z froze at -0.10
    on every land-over descent (cmd -0.30 + vi = -0.40 = the 0.4 m/s vertical clamp) and the body came down at
    0.36-0.39 m/s: touchdown 0.285-0.298 against the 0.3 limit.

    -> (vi, drive, saturated): drive = |ki (cmd - v)| horizontal (m/s^2, how fast vi WOULD change: the settle gate
    before a landing uses it), saturated = the horizontal clip was active."""
    vi = np.asarray(vi, float)
    c, s_ = math.cos(yaw), math.sin(yaw)
    Rh = np.array([[c, s_, 0.0], [-s_, c, 0.0], [0.0, 0.0, 1.0]])          # world -> heading frame
    sent_h, v_h = Rh @ (np.asarray(cmd, float) + vi), Rh @ np.asarray(v, float)
    vmax = np.asarray(max_lin_vel, float)
    clip_v = np.abs(sent_h) > vmax
    a = np.asarray(kv, float) * (np.clip(sent_h, -vmax, vmax) - v_h) / mass
    clip_a = np.abs(a) >= np.asarray(max_lin_acc, float)
    sat = clip_v | clip_a
    sat_xy = bool(sat[0] or sat[1])
    free = np.array([not sat_xy, not sat_xy, not bool(sat[2])], float)
    e = np.asarray(cmd, float) - np.asarray(v, float)
    if desaturate and sat[2]:
        amax = np.asarray(max_lin_acc, float)
        cand = np.clip(vi + ki * e * dt, -lim, lim)
        x0 = _excess(sent_h, v_h, kv, mass, vmax, amax)
        x1 = _excess(Rh @ (np.asarray(cmd, float) + cand), v_h, kv, mass, vmax, amax)
        if sat[2] and x1[2] < x0[2] - 1e-12:                    # vertical only (see above)
            free[2] = 1.0
    vi = np.clip(vi + ki * e * dt * free, -lim, lim)
    return vi, float(math.hypot(ki * e[0], ki * e[1])), sat_xy


class PositionLoop:
    """PI position -> velocity command (world), indoor limits; yaw P -> yaw rate."""

    def __init__(self, gains: PosGains | None = None):
        self.g = gains or PosGains()
        self.i = np.zeros(3)

    def reset(self):
        self.i[:] = 0.0

    def update(self, p, p_sp, dt, yaw=0.0, yaw_sp=None, v=None):
        g = self.g
        v_meas = v
        e = np.asarray(p_sp, float) - p
        v = np.array([g.kp_xy * e[0], g.kp_xy * e[1], g.kp_z * e[2]]) + self.i
        n = math.hypot(v[0], v[1])
        sat_xy = n > g.v_max_xy
        if sat_xy:
            v[:2] *= g.v_max_xy / n
        sat_z = not (-g.v_down <= v[2] <= g.v_up)
        v[2] = max(-g.v_down, min(g.v_up, v[2]))
        # anti-windup: integrate only near the setpoint and while the output is not clamped (a climb or a long move
        # must not charge the integrator: found by the offline z-step test, 12 cm hover offset + 20-30 % overshoot)
        near = np.abs(e) < g.i_zone
        if g.i_steady_mps is not None and v_meas is not None:
            near = near | (np.abs(np.asarray(v_meas, float)) < g.i_steady_mps)   # steady offset: integrate it away
        ki = np.array([g.ki_xy, g.ki_xy, g.ki_z]) * near * np.array([not sat_xy, not sat_xy, not sat_z])
        self.i = np.clip(self.i + e * dt * ki, -g.i_max, g.i_max)
        yr = 0.0
        if yaw_sp is not None:
            yr = max(-g.yaw_rate_max, min(g.yaw_rate_max, g.kp_yaw * math.atan2(math.sin(yaw_sp - yaw), math.cos(yaw_sp - yaw))))
        return v, yr


def load_gains(path=None):
    """(VelGains, PosGains) from config/flight.yaml (written by scripts/tune_flight.py)."""
    from pathlib import Path

    import yaml
    p = Path(path) if path else Path(__file__).resolve().parents[1] / "config/flight.yaml"
    d = yaml.safe_load(p.read_text())
    vc, pl = d["velocity_controller"], d["position_loop"]
    vg = VelGains(velocity=tuple(vc["velocityGain"]), attitude=tuple(vc["attitudeGain"]),
                  angular_rate=tuple(vc["angularRateGain"]), max_lin_acc=tuple(vc["maximumLinearAcceleration"]),
                  max_tilt_deg=vc["max_tilt_deg"])
    pg = PosGains(**{k: pl[k] for k in ("kp_xy", "ki_xy", "kp_z", "ki_z", "i_max", "v_max_xy", "v_up", "v_down")})
    return vg, pg


class WindObserver:
    """Wind / disturbance feed-forward for the flight node (flag wind_hold; the plugin itself is P-only on velocity).

    The external horizontal force (wind drag, a payload offset) is estimated from what the robot measures anyway:
        d_hat = m a  -  F_thrust,h          F_thrust,h = m g (R e3)_xy / (R e3)_z    (level flight: thrust = weight)
    i.e. "the body tilts into the wind, and the tilt not explained by acceleration is the disturbance". It is low-passed
    (tau) and fed forward as a velocity bias v_ff = -d_hat / kv, so the plugin's force kv (v_cmd + v_ff - v) cancels it
    without first needing a position or velocity error. A pure estimate (not an integrator of an error), so it cannot
    wind up; it is clipped at the plugin's authority (m x max_lin_acc / kv per axis: beyond that the plugin saturates
    whatever it is told). Root cause it fixes: docs/flight_control.md 5 (INC-2026-11-28-15)."""

    def __init__(self, mass, kv, max_lin_acc, tau=0.4):
        self.mass, self.kv = float(mass), np.asarray(kv, float)[:2]
        self._acc = np.asarray(max_lin_acc, float)[:2]
        self.lim = self.mass * self._acc / self.kv
        self.tau = tau
        self.d = np.zeros(2)
        self._v = None
        self.a = np.zeros(2)

    def reset(self):
        self.d[:] = 0.0
        self._v = None
        self.a[:] = 0.0

    def update(self, v, R, dt, mass=None):
        if mass is not None:                                      # the payload changes the mass (and the authority)
            self.mass = float(mass)
            self.lim = self.mass * self._acc / self.kv
        v = np.asarray(v, float)[:2]
        if self._v is not None and dt > 0:
            k = min(1.0, dt / 0.1)
            self.a += k * ((v - self._v) / dt - self.a)          # 0.1 s low-pass on the differentiated velocity
        self._v = v.copy()
        b3 = np.asarray(R, float)[:, 2]
        f_h = self.mass * G * b3[:2] / max(b3[2], 0.5)
        d_meas = self.mass * self.a - f_h
        self.d += min(1.0, dt / self.tau) * (d_meas - self.d)
        return np.clip(-self.d / self.kv, -self.lim, self.lim)

    def authority(self):
        return self.lim
