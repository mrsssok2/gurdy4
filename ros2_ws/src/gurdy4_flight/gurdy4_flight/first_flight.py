"""First-flight mission (ROS-free core): arm -> climb to 1 m -> settle -> hover 10 s -> land -> disarm, plus the
pass/fail evaluation. The SAME code runs behind the Gazebo node (scripts/first_flight.py) and the offline dry run
(`--offline`: QuadModel + the plugin stand-in), so the logic is tested before Gazebo exists.

Input per tick: sim time + base_link pose (position, quaternion x y z w). Velocity is differentiated from the pose
(frame-agnostic: the gz odometry twist frame is not relied on). Output per tick: enable (bool) + the twist for the
MulticopterVelocityControl plugin (linear in the HEADING frame, as flight_sim; yaw rate).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .control import PositionLoop, load_gains

CFG_PATH = Path(__file__).resolve().parents[1] / "config/first_flight.yaml"


def load_cfg(path=None, heldout=None) -> dict:
    """first_flight.yaml. heldout (default env GURDY4_HELDOUT): a held-out block's SEQUENCE keys replace the dev ones;
    pass / abort always stay the dev blocks."""
    import os
    c = yaml.safe_load(Path(path or CFG_PATH).read_text())
    h = os.environ.get("GURDY4_HELDOUT", "") if heldout is None else str(heldout)
    blk = c.get(f"heldout_v{h}") if h else None
    if blk:
        c["sequence"].update(blk.get("sequence", {}))
        c["_heldout"] = f"heldout_v{h}"
    return c


def quat_to_rpy(qx, qy, qz, qw):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def tilt_deg(roll, pitch):
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))


@dataclass
class Cmd:
    enable: bool
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0


@dataclass
class Mission:
    cfg: dict = field(default_factory=load_cfg)
    phase: str = "wait_odom"
    t0: float | None = None
    t_phase: float = 0.0
    p0: np.ndarray | None = None
    yaw0: float = 0.0
    abort_reason: str = ""
    rows: list = field(default_factory=list)
    events: list = field(default_factory=list)

    flags: dict = field(default_factory=dict)

    def __post_init__(self):
        _, pg = load_gains()
        if self.flags.get("pos_integrator_steady"):
            pg.i_steady_mps = 0.05
        self.pl = PositionLoop(pg)
        self.pg = pg
        self._last = None             # (t, p)
        self.v = np.zeros(3)
        self._still_t = 0.0
        self._td_t = 0.0
        self.touchdown_vz = None
        self.max_tilt = 0.0

    # ---------------------------------------------------------------- helpers
    def _goto(self, phase, t):
        self.phase, self.t_phase = phase, t
        self.events.append((round(t, 3), phase))

    @property
    def done(self):
        return self.phase in ("done", "error")

    def _hold(self, p, yaw, sp, dt):
        vw, yr = self.pl.update(p, sp, dt, yaw, self.yaw0, v=self.v)
        return vw, yr

    def _heading(self, vw, yaw, yr, enable=True):
        c, s = math.cos(yaw), math.sin(yaw)
        return Cmd(enable, c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1], float(vw[2]), yr)

    # ---------------------------------------------------------------- main step
    def step(self, t, p, q, dt=None) -> Cmd:
        S, A = self.cfg["sequence"], self.cfg["abort"]
        p = np.asarray(p, float)
        roll, pitch, yaw = quat_to_rpy(*q)
        if self._last is not None:
            ddt = t - self._last[0]
            if ddt > 1e-6:
                v_raw = (p - self._last[1]) / ddt
                a = min(1.0, ddt / 0.05)                   # 50 ms low-pass on the differentiated pose
                self.v = self.v + a * (v_raw - self.v)
        dt = dt or (t - self._last[0] if self._last else 1.0 / S["control_hz"])
        self._last = (t, p.copy())
        if self.t0 is None:
            self.t0 = t
        tl = t - self.t_phase
        airborne = self.phase in ("arm", "climb", "settle", "hover", "land", "abort")
        if airborne:
            self.max_tilt = max(self.max_tilt, tilt_deg(roll, pitch))
        cmd = Cmd(False)

        # aborts (in the air): emergency descent, never a motor cut
        if self.phase in ("climb", "settle", "hover", "land"):
            why = None
            if p[2] > A["alt_max_m"]:
                why = f"altitude {p[2]:.2f} m > {A['alt_max_m']} m"
            elif tilt_deg(roll, pitch) > A["tilt_deg"]:
                why = f"tilt {tilt_deg(roll, pitch):.0f} deg > {A['tilt_deg']}"
            elif np.linalg.norm(p[:2] - self.p0[:2]) > A["xy_m"]:
                why = f"drifted {np.linalg.norm(p[:2] - self.p0[:2]):.2f} m > {A['xy_m']} m"
            elif t - self.t0 > S["total_timeout_s"]:
                why = "total timeout"
            if why:
                self.abort_reason = why
                self._goto("abort", t)
                tl = 0.0

        ph = self.phase
        if ph == "wait_odom":
            # standing still for 1 s -> record the takeoff point
            self._still_t = self._still_t + dt if np.linalg.norm(self.v) < 0.02 else 0.0
            if self._still_t >= 1.0:
                self.p0, self.yaw0 = p.copy(), yaw
                self._goto("arm", t)
            elif t - self.t0 > 30.0:
                self.abort_reason = "robot never stood still on the ground (spawn problem?)"
                self._goto("error", t)
        elif ph == "arm":
            cmd = Cmd(True)
            if tl >= S["arm_s"]:
                self.pl.reset()
                self._goto("climb", t)
        elif ph == "climb":
            sp = np.array([self.p0[0], self.p0[1], S["target_alt_m"]])
            vw, yr = self._hold(p, yaw, sp, dt)
            if p[2] < S["target_alt_m"] - 0.05:
                vw[2] = self.pg.v_up
            else:
                self.pl.reset()
                self._goto("settle", t)
            if tl > S["climb_timeout_s"]:
                self.abort_reason = f"did not reach {S['target_alt_m']} m in {S['climb_timeout_s']} s (z {p[2]:.2f})"
                self._goto("abort", t)
            cmd = self._heading(vw, yaw, yr)
        elif ph in ("settle", "hover"):
            sp = np.array([self.p0[0], self.p0[1], S["target_alt_m"]])
            vw, yr = self._hold(p, yaw, sp, dt)
            cmd = self._heading(vw, yaw, yr)
            if ph == "settle" and tl >= S["settle_s"]:
                self._goto("hover", t)
            elif ph == "hover" and tl >= S["hover_s"]:
                self._goto("land", t)
        elif ph in ("land", "abort"):
            sp = np.array([self.p0[0], self.p0[1], p[2]])
            vw, yr = self._hold(p, yaw, sp, dt)
            bias = float(self.pl.i[2])                 # hover bias fed forward (flight_control.md finding 3)
            above = p[2] - self.p0[2]
            if ph == "land":
                vw[2] = (-0.3 if above > S["slow_descent_above_ground_m"] else -0.12) + bias
            else:
                vw[2] = (-0.3 if above > 0.3 else -0.2) + bias
            cmd = self._heading(vw, yaw, yr)
            if above <= 0.05:
                # touchdown speed = the fastest descent in the last 5 cm (no contact sensor in the sim). Was "vz when
                # back at the start height": never triggered when landing tilted (feet touch higher; wind test)
                vz = float(self.v[2])
                self.touchdown_vz = vz if self.touchdown_vz is None else min(self.touchdown_vz, vz)
            if above <= S["touchdown_band_m"] and abs(self.v[2]) < S["touchdown_still_mps"]:
                self._td_t += dt
            else:
                self._td_t = 0.0
            if self._td_t >= S["touchdown_hold_s"]:
                self._goto("disarm", t)
                cmd = Cmd(False)
            elif ph == "land" and tl > S["land_timeout_s"]:
                self.abort_reason = "landing timeout"
                self._goto("abort", t)
        elif ph == "disarm":
            cmd = Cmd(False)
            if tl >= S["disarm_wait_s"]:
                self._goto("done", t)
        self.rows.append([t, self.phase, *p, *self.v, roll, pitch, yaw, int(cmd.enable), cmd.vx, cmd.vy, cmd.vz,
                          cmd.yaw_rate])
        return cmd

    def odom_stale(self):
        """Called by the node's wall-clock watchdog: no odometry for odom_stale_s."""
        if self.phase in ("climb", "settle", "hover", "land"):
            self.abort_reason = "odometry stale"
            self._goto("abort", self._last[0] if self._last else 0.0)


COLUMNS = ["t", "phase", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw", "enable", "cmd_vx", "cmd_vy",
           "cmd_vz", "cmd_wz"]


def evaluate(m: Mission) -> dict:
    """Pass / fail per check (value, threshold, ok) + overall. Missing phases fail with a reason."""
    P = m.cfg["pass"]
    S = m.cfg["sequence"]
    rows = m.rows
    hov = [r for r in rows if r[1] == "hover"]
    checks = {}

    def chk(name, value, thr, ok, unit=""):
        checks[name] = {"value": None if value is None else round(float(value), 4), "threshold": thr, "ok": bool(ok),
                        "unit": unit}

    reached = [e[1] for e in m.events]
    completed = "done" in reached and "abort" not in reached and m.phase == "done"
    chk("sequence_completed", 1.0 if completed else 0.0, 1, completed)
    if hov:
        z = np.array([r[4] for r in hov])
        xy = np.array([[r[2], r[3]] for r in hov])
        err = z - S["target_alt_m"]
        chk("alt_err_max_m", np.max(np.abs(err)), P["alt_err_max_m"], np.max(np.abs(err)) <= P["alt_err_max_m"], "m")
        rms = math.sqrt(float(np.mean(err ** 2)))
        chk("alt_err_rms_m", rms, P["alt_err_rms_m"], rms <= P["alt_err_rms_m"], "m")
        drift = float(np.max(np.linalg.norm(xy - xy[0], axis=1)))
        chk("xy_drift_max_m", drift, P["xy_drift_max_m"], drift <= P["xy_drift_max_m"], "m")
        hs = hov[-1][0] - hov[0][0]
        chk("hover_window_s", hs, S["hover_s"], hs >= S["hover_s"] - 2.0 / S["control_hz"], "s")
    else:
        for k in ("alt_err_max_m", "alt_err_rms_m", "xy_drift_max_m", "hover_window_s"):
            chk(k, None, P.get(k, S["hover_s"]), False)
    chk("tilt_max_deg", m.max_tilt, P["tilt_max_deg"], m.max_tilt <= P["tilt_max_deg"], "deg")
    tv = m.touchdown_vz
    chk("touchdown_vz_mps", None if tv is None else abs(tv), P["touchdown_vz_max_mps"],
        tv is not None and abs(tv) <= P["touchdown_vz_max_mps"], "m/s")
    if m.p0 is not None and rows:
        off = float(np.linalg.norm(np.array(rows[-1][2:4]) - m.p0[:2]))
        chk("landing_offset_m", off, P["landing_offset_max_m"], off <= P["landing_offset_max_m"] and completed, "m")
    else:
        chk("landing_offset_m", None, P["landing_offset_max_m"], False, "m")
    ok = all(c["ok"] for c in checks.values())
    return {"pass": ok, "checks": checks, "abort_reason": m.abort_reason, "events": m.events}


def summary_md(res: dict, title="First flight") -> str:
    lines = [f"# {title}: **{'PASS' if res['pass'] else 'FAIL'}**", ""]
    if res["abort_reason"]:
        lines += [f"Abort / error: {res['abort_reason']}", ""]
    lines += ["| check | value | threshold | ok |", "|---|---|---|---|"]
    for k, c in res["checks"].items():
        v = "n/a" if c["value"] is None else f"{c['value']:.3f} {c['unit']}".strip()
        lines.append(f"| {k} | {v} | {c['threshold']} | {'yes' if c['ok'] else '**NO**'} |")
    lines += ["", "Events: " + ", ".join(f"{t:.2f} s {p}" for t, p in res["events"])]
    return "\n".join(lines) + "\n"
