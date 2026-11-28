"""Scripted crawl gait for Gurdy 4.0 (body-frame foot paths -> per-leg IK), used alone (baseline) or as the base of
the residual policy (walk_env reward "v4").

* One leg swings at a time (duty 0.75), cycle = the policy's gait clock (0.8 s); order front, right, back, left
  (phase offsets 0, 0.75, 0.5, 0.25 for legs 0, 1, 2, 3).
* Stance feet move against the command: d_i = -(vx, vy) - wz x p_i per second; the stroke is clipped to STROKE_MAX.
* Body sway: before and during each swing, every foot target moves SWAY_M towards the swinging leg (= the body moves
  away from it), so the CoM leaves the support edge of the diamond (marginal with one foot up).
* Zero command (|v| < 0.01 and |wz| < 0.05): no stepping, all feet at the stance pose.
* IK: hip yaw = angle of the foot about the yaw axis; hip pitch + knee = planar 2-link IK in the leg plane (Newton,
  from the MuJoCo model's own geometry, or from the URDF: Crawl.from_geometry(geometry_from_urdf()), MuJoCo-free).
* Presets (PRESETS): "v1" = the crawl measured in MuJoCo on 2026-11-27 (torque 64 / 34 / 60 % of rating);
  "gentle" = slower cycle, shorter stride, lower lift, more sway (flag gentle_crawl; docs/gait_torque_study.md).
"""
from __future__ import annotations

import math

import numpy as np

T_CYCLE, DUTY, LIFT_M, SWAY_M, STROKE_MAX = 0.8, 0.75, 0.02, 0.03, 0.05
OFFSETS = np.array([0.0, 0.75, 0.5, 0.25])
PRESETS = {
    "v1": dict(t_cycle=0.8, duty=0.75, lift_m=0.02, sway_m=0.03, stroke_max=0.05),
    # chosen by scripts/gait_torque_study.py (predicted, calibrated on the v1 MuJoCo measurement): see the doc
    # predicted 43 / 23 / 37 % (yaw / pitch / knee) vs v1's measured 64 / 34 / 60; speed capacity 0.056 (v1 0.083) m/s;
    # sway (= CoM margin with one foot up) kept at 30 mm. Fallback: sway 0.025 -> 35 / 21 / 32 %, margin 25 mm.
    "gentle": dict(t_cycle=1.2, duty=0.75, lift_m=0.012, sway_m=0.03, stroke_max=0.05),
    # MEASURED (MuJoCo on Colab, 2026-11-28): gentle 52 / 22 / 46 %, forward 0.042 m/s, 0 falls -> hip yaw misses 50 %.
    # Fallback: the same with 25 mm sway (CoM margin 25 mm, still >= the 20 mm leg_load check). Flag gentle_crawl too.
    "gentle25": dict(t_cycle=1.2, duty=0.75, lift_m=0.012, sway_m=0.025, stroke_max=0.05),
}


def geometry_from_urdf(model=None):
    """Leg geometry for Crawl from the URDF (gurdy4_core.URDFModel, numpy only): what Crawl(m) reads from MuJoCo."""
    if model is None:
        import sys
        from pathlib import Path
        root = Path(__file__).resolve().parents[1]
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from gurdy4_core.urdf_model import URDFModel
        model = URDFModel.from_xacro()
    pt = lambda name: np.asarray(model.point(name), float)  # noqa: E731
    return dict(hip=np.array([pt(f"hip_{i}") for i in range(4)]), femur=np.array([pt(f"femur_{i}") for i in range(4)]),
                tibia=np.array([pt(f"tibia_{i}") for i in range(4)]), foot=np.array([pt(f"foot_{i}") for i in range(4)]))


class Crawl:
    def __init__(self, m=None, preset="v1", geometry=None, **params):
        """m: a MuJoCo model (geometry read from it) or None with geometry=geometry_from_urdf(). preset: PRESETS key;
        params override single values (t_cycle, duty, lift_m, sway_m, stroke_max)."""
        p = {**PRESETS[preset], **params}
        self.t_cycle, self.duty, self.lift_m, self.sway_m, self.stroke_max = (
            p["t_cycle"], p["duty"], p["lift_m"], p["sway_m"], p["stroke_max"])
        self.preset = preset
        if m is None:
            g = geometry or geometry_from_urdf()
            self._set_geometry(g["hip"], g["femur"], g["tibia"], g["foot"])
            return
        import mujoco
        d = mujoco.MjData(m)
        d.qpos[:] = 0
        d.qpos[3] = 1.0
        mujoco.mj_forward(m, d)
        self._set_geometry(np.array([d.xpos[m.body(f"hip_{i}").id] for i in range(4)]),
                           np.array([d.xpos[m.body(f"femur_{i}").id] for i in range(4)]),
                           np.array([d.xpos[m.body(f"tibia_{i}").id] for i in range(4)]),
                           np.array([d.site_xpos[m.site(f"foot_{i}_site").id] for i in range(4)]))

    def speed_capacity(self):
        """Largest body speed (m/s) the stroke limit allows: stroke_max over the stance time."""
        return self.stroke_max / (self.duty * self.t_cycle)

    def _set_geometry(self, hip, pitch, knee, foot):
        self.a = np.array([math.atan2(hip[i][1], hip[i][0]) for i in range(4)])
        self.yaw = np.array(hip, float)                                               # yaw axis (body frame)
        pitch, knee, foot = np.array(pitch, float), np.array(knee, float), np.array(foot, float)
        self.hip_len = float(np.linalg.norm((pitch - self.yaw)[0, :2]))
        self.pitch_z = float(pitch[0, 2])
        self.L1 = float(np.linalg.norm(knee[0] - pitch[0]))
        self.L2 = float(np.linalg.norm(foot[0] - knee[0]))
        self.neutral = foot.copy()                                                    # stance pose (all zero)
        self.q_prev = np.zeros((4, 2))

    def _planar_ik(self, rho, h):
        """Pitch p, knee k so that (L1 cos p - L2 sin(p+k), -L1 sin p - L2 cos(p+k)) = (rho, h), for 4 legs."""
        q = self.q_prev.copy()
        L1, L2 = self.L1, self.L2
        for _ in range(8):
            p, k = q[:, 0], q[:, 1]
            th = p + k
            fx = L1 * np.cos(p) - L2 * np.sin(th) - rho
            fz = -L1 * np.sin(p) - L2 * np.cos(th) - h
            j11 = -L1 * np.sin(p) - L2 * np.cos(th)
            j12 = -L2 * np.cos(th)
            j21 = -L1 * np.cos(p) + L2 * np.sin(th)
            j22 = L2 * np.sin(th)
            det = j11 * j22 - j12 * j21
            det = np.where(np.abs(det) < 1e-9, 1e-9, det)
            q[:, 0] -= (j22 * fx - j12 * fz) / det
            q[:, 1] -= (-j21 * fx + j11 * fz) / det
        self.q_prev = q
        return q

    def feet(self, t, cmd):
        """Body-frame foot targets (4 x 3) at time t for command (vx, vy, wz)."""
        cmd = np.asarray(cmd, float)
        if np.hypot(cmd[0], cmd[1]) < 0.01 and abs(cmd[2]) < 0.05:
            return self.neutral.copy()
        ph = (t / self.t_cycle + OFFSETS) % 1.0
        sw = 1.0 - self.duty
        out = self.neutral.copy()
        for i in range(4):
            p = self.neutral[i]
            dvec = -np.array([cmd[0] - cmd[2] * p[1], cmd[1] + cmd[2] * p[0]])       # stance foot velocity
            stroke = dvec * self.duty * self.t_cycle
            n = np.linalg.norm(stroke)
            if n > self.stroke_max:
                stroke *= self.stroke_max / n
            if ph[i] < sw:                                   # swing: from the back of the stroke to the front
                u = ph[i] / sw
                out[i, :2] += stroke * (0.5 - u)
                out[i, 2] += self.lift_m * math.sin(math.pi * u)
            else:                                            # stance: front -> back
                u = (ph[i] - sw) / self.duty
                out[i, :2] += stroke * (u - 0.5)
        # body sway away from the swinging leg (feet move towards it in the body frame)
        shift = np.zeros(2)
        for j in range(4):
            x = ((t / self.t_cycle + OFFSETS[j]) % 1.0)
            # weight 1 during swing [0, sw), cosine ramps over 0.1 cycle before and after
            w = 0.0
            if x < sw:
                w = 1.0
            elif x > 1.0 - 0.1:
                w = 0.5 - 0.5 * math.cos(math.pi * (x - 0.9) / 0.1)
            elif x < sw + 0.1:
                w = 0.5 + 0.5 * math.cos(math.pi * (x - sw) / 0.1)
            shift += w * self.sway_m * np.array([math.cos(self.a[j]), math.sin(self.a[j])])
        out[:, :2] += shift
        return out

    def joints(self, feet):
        """Joint targets (12, order yaw, pitch, knee per leg) for body-frame foot targets."""
        rel = feet[:, :2] - self.yaw[:, :2]
        psi = np.arctan2(rel[:, 1], rel[:, 0]) - self.a
        psi = (psi + np.pi) % (2 * np.pi) - np.pi
        rho = np.linalg.norm(rel, axis=1) - self.hip_len
        h = feet[:, 2] - self.pitch_z
        pk = self._planar_ik(rho, h)
        return np.column_stack([psi, pk[:, 0], pk[:, 1]]).ravel()

    def q(self, t, cmd):
        return self.joints(self.feet(t, cmd))
