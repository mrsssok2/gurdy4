"""Offline flight runner: QuadModel + VelocityController (plugin stand-in) + PositionLoop + a flight sequencer
(takeoff from stance, hold / waypoints, landing with touchdown detection, emergency landing) and disturbances
(payload attach, wind gusts, sensor noise, battery state). Physics 500 Hz, control 250 Hz.

Altitudes are FEET heights above the floor (what the downward ToF sees, minus the leg length), like the mode manager.
Landing profile (design.md 3.2 / modes.yaml): -0.3 m/s down to 0.15 m feet height, then -0.12 m/s; emergency:
-0.3 m/s down to 0.3 m, then -0.2 m/s (so touchdown stays <= 0.3 m/s). Touchdown = 4 feet in contact and |vz| < 0.1
m/s for 0.1 s (foot contact switches / servo load + the vertical speed estimate); then the collective ramps to zero over
1 s and the controller is disabled (motors only stop on the ground).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .control import PosGains, PositionLoop, VelGains, VelocityController
from .quad_model import QuadModel, QuadParams


@dataclass
class Log:
    t: list = field(default_factory=list)
    p: list = field(default_factory=list)
    v: list = field(default_factory=list)
    eul: list = field(default_factory=list)
    f: list = field(default_factory=list)
    phase: list = field(default_factory=list)
    feet_h: list = field(default_factory=list)
    volts: list = field(default_factory=list)
    power: list = field(default_factory=list)
    vcmd: list = field(default_factory=list)

    def arr(self, k):
        return np.array(getattr(self, k))


class FlightSim:
    def __init__(self, P: QuadParams, vgains: VelGains | None = None, pgains: PosGains | None = None, dt=0.002,
                 ctrl_div=2, noise_v=0.0, noise_p=0.0, seed=0, mass_ctrl=None, soc0=1.0, p0=(0.0, 0.0, None),
                 cfg_modes=None):
        self.m = QuadModel(P, p0=p0, soc0=soc0)
        self.vc = VelocityController(P, vgains, mass_ctrl=mass_ctrl)
        self.pl = PositionLoop(pgains)
        self.dt, self.div = dt, ctrl_div
        self.rng = np.random.default_rng(seed)
        self.noise_v, self.noise_p = noise_v, noise_p
        self.h0 = -min(P.feet[:, 2]) + P.foot_radius          # CoM height above the floor when standing level
        self.phase = "ground"
        self.sp = None                                          # (x, y, feet height) setpoint
        self.yaw_sp = None
        self.waypoints: list = []
        self.wp_tol = 0.1
        self._td_t = 0.0
        self._ramp_t = None
        self.f = np.zeros(4)
        self.log = Log()
        self.events: list = []
        self._k = 0
        self.max_tilt = 0.0

    # ---------------------------------------------------------------- commands (what the mode manager calls)
    def takeoff(self, alt=0.6):
        self.vc.enable(True)
        self.pl.reset()
        p = self.m.p
        self.sp = np.array([p[0], p[1], alt])
        self.phase = "takeoff"
        self.events.append((self.m.t, "takeoff"))

    def goto(self, x, y, alt, yaw=None):
        self.sp = np.array([x, y, alt], float)
        self.yaw_sp = yaw
        if self.phase in ("hold", "takeoff"):
            self.phase = "hold"

    def follow(self, waypoints, tol=0.1):
        self.waypoints = [np.array(w, float) for w in waypoints]
        self.wp_tol = tol
        self.goto(*self.waypoints.pop(0))

    def land(self):
        self.sp = np.array([self.m.p[0], self.m.p[1], 0.0])
        self.phase = "land"
        self.events.append((self.m.t, "land"))

    def emergency(self):
        self.sp = np.array([self.m.p[0], self.m.p[1], 0.0])
        self.phase = "emergency"
        self.events.append((self.m.t, "emergency"))

    def attach_payload(self, P_new: QuadParams):
        """The plant changes (mass, CoM, inertia); the controller keeps its mass (as the plugin would)."""
        st = (self.m.p.copy(), self.m.v.copy(), self.m.R.copy(), self.m.w.copy(), self.m.rotor_w.copy())
        self.m.P = P_new
        self.m.p, self.m.v, self.m.R, self.m.w, self.m.rotor_w = st
        self.events.append((self.m.t, f"payload -> {P_new.mass:.3f} kg"))

    # ---------------------------------------------------------------- loop
    def _measure(self):
        m = self.m
        p = m.p + (self.rng.normal(0, self.noise_p, 3) if self.noise_p else 0)
        v = m.v + (self.rng.normal(0, self.noise_v, 3) if self.noise_v else 0)
        return p, v, m.R, m.w

    def _control(self, dt):
        m = self.m
        p, v, R, w = self._measure()
        feet_h = m.feet_height()
        yaw = math.atan2(R[1, 0], R[0, 0])
        if self.phase in ("ground", "disarmed"):
            self.f = np.zeros(4)
            return
        if self.phase in ("takeoff", "hold"):
            sp = np.array([self.sp[0], self.sp[1], self.sp[2] + self.h0])
            vw, yr = self.pl.update(p, sp, dt, yaw, self.yaw_sp)
            if self.phase == "takeoff":
                vw[2] = self.pl.g.v_up if feet_h < self.sp[2] - 0.05 else vw[2]
                if feet_h >= self.sp[2] - 0.05:
                    self.pl.reset()
                    self.phase = "hold"
                    self.events.append((m.t, "at altitude"))
            if self.phase == "hold" and self.waypoints and np.linalg.norm(p - sp) < self.wp_tol:
                self.goto(*self.waypoints.pop(0))
        elif self.phase in ("land", "emergency", "touchdown"):
            sp = np.array([self.sp[0], self.sp[1], p[2]])
            vw, yr = self.pl.update(p, sp, dt, yaw, None)
            # descent profile + the vertical bias the position integrator learned in hover (frozen here: e_z = 0).
            # Without it an unannounced payload sinks faster than commanded: found by test_carrying_payload (100 g:
            # 0.32 m/s at touchdown instead of 0.12) because the plugin's velocity loop has no integrator.
            bias = float(self.pl.i[2])
            if self.phase == "land":
                vw[2] = (-0.3 if feet_h > 0.15 else -0.12) + bias
            elif self.phase == "emergency":
                vw[2] = (-0.3 if feet_h > 0.3 else -0.2) + bias
            else:
                vw[2] = -0.12 + bias
            if m.contacts.sum() >= 1 and self.phase != "touchdown":
                self.phase = "touchdown"
                self.events.append((m.t, f"first contact vz={m.v[2]:.3f}"))
            if self.phase == "touchdown":
                if m.contacts.sum() == 4 and abs(v[2]) < 0.1:
                    self._td_t += dt
                else:
                    self._td_t = 0.0
                if self._td_t >= 0.1 and self._ramp_t is None:
                    self._ramp_t = m.t
                    self.events.append((m.t, "touchdown confirmed"))
                if self._ramp_t is not None:
                    self.vc.collective_scale = max(0.0, 1.0 - (m.t - self._ramp_t) / 1.0)
                    if self.vc.collective_scale <= 0.0:
                        self.vc.enable(False)
                        self.vc.collective_scale = 1.0
                        self.phase = "disarmed"
                        self.events.append((m.t, "disarmed"))
                        self.f = np.zeros(4)
                        return
        c, s = math.cos(yaw), math.sin(yaw)
        vh = np.array([c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1], vw[2]])   # world -> heading frame (plugin input)
        self.vc.command(*vh, yaw_rate=yr)
        self.f = self.vc.update((p, v, R, w), dt, m.thrust_max_now())
        self.log.vcmd.append(vw.copy())

    def run(self, seconds, until=None, log_every=5):
        n = int(round(seconds / self.dt))
        for _ in range(n):
            if self._k % self.div == 0:
                self._control(self.dt * self.div)
            self.m.step(self.dt, self.f)
            self.max_tilt = max(self.max_tilt, self.m.tilt_deg()) if self.phase not in ("ground", "disarmed") else self.max_tilt
            if self._k % log_every == 0:
                L, m = self.log, self.m
                L.t.append(m.t); L.p.append(m.p.copy()); L.v.append(m.v.copy()); L.eul.append(m.euler())
                L.f.append(self.f.copy()); L.phase.append(self.phase); L.feet_h.append(m.feet_height())
                L.volts.append(m.v_loaded); L.power.append(m.power_w)
            self._k += 1
            if until and until(self):
                return True
        return False


# ------------------------------------------------------------------ metrics
def step_metrics(t, y, y0, y1, t0, band=0.05, tail_s=0.5):
    """Step response of y after t0 from y0 towards the command y1:
    overshoot = max beyond the command (fraction of the step); ss_error = |final - command| / step (final = mean of
    the last tail_s); settle_s = last time y is outside +-band of the FINAL value; rise_s = 10 -> 90 % of the final
    value (nan if never reached)."""
    m = t >= t0
    t, y = t[m] - t0, y[m]
    step = y1 - y0
    if abs(step) < 1e-9:
        return {"overshoot": 0.0, "ss_error": 0.0, "settle_s": 0.0, "rise_s": 0.0}
    yn = (y - y0) / step
    fin = float(yn[t >= t[-1] - tail_s].mean())
    over = max(0.0, float(yn.max()) - 1.0)
    out = np.abs(yn - fin) > band * max(abs(fin), 1e-6)
    settle = float(t[np.where(out)[0][-1]]) if out.any() else 0.0
    r10, r90 = np.where(yn >= 0.1 * fin)[0], np.where(yn >= 0.9 * fin)[0]
    rise = float(t[r90[0]] - t[r10[0]]) if len(r10) and len(r90) else math.nan
    return {"overshoot": over, "ss_error": abs(1.0 - fin), "settle_s": settle, "rise_s": rise}
