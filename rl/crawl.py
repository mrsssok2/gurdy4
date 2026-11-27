"""Scripted crawl gait for Gurdy 4.0 (body-frame foot paths -> per-leg IK), used alone (baseline) or as the base of
the residual policy (walk_env reward "v4").

* One leg swings at a time (duty 0.75), cycle = the policy's gait clock (0.8 s); order front, right, back, left
  (phase offsets 0, 0.75, 0.5, 0.25 for legs 0, 1, 2, 3).
* Stance feet move against the command: d_i = -(vx, vy) - wz x p_i per second; the stroke is clipped to STROKE_MAX.
* Body sway: before and during each swing, every foot target moves SWAY_M towards the swinging leg (= the body moves
  away from it), so the CoM leaves the support edge of the diamond (marginal with one foot up).
* Zero command (|v| < 0.01 and |wz| < 0.05): no stepping, all feet at the stance pose.
* IK: hip yaw = angle of the foot about the yaw axis; hip pitch + knee = planar 2-link IK in the leg plane (Newton,
  from the MuJoCo model's own geometry).
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

T_CYCLE, DUTY, LIFT_M, SWAY_M, STROKE_MAX = 0.8, 0.75, 0.02, 0.03, 0.05
OFFSETS = np.array([0.0, 0.75, 0.5, 0.25])


class Crawl:
    def __init__(self, m: mujoco.MjModel):
        d = mujoco.MjData(m)
        d.qpos[:] = 0
        d.qpos[3] = 1.0
        mujoco.mj_forward(m, d)
        self.a = np.array([math.atan2(d.xpos[m.body(f"hip_{i}").id][1], d.xpos[m.body(f"hip_{i}").id][0]) for i in range(4)])
        self.yaw = np.array([d.xpos[m.body(f"hip_{i}").id] for i in range(4)])        # yaw axis (body frame)
        pitch = np.array([d.xpos[m.body(f"femur_{i}").id] for i in range(4)])
        knee = np.array([d.xpos[m.body(f"tibia_{i}").id] for i in range(4)])
        foot = np.array([d.site_xpos[m.site(f"foot_{i}_site").id] for i in range(4)])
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
        ph = (t / T_CYCLE + OFFSETS) % 1.0
        sw = 1.0 - DUTY
        out = self.neutral.copy()
        for i in range(4):
            p = self.neutral[i]
            dvec = -np.array([cmd[0] - cmd[2] * p[1], cmd[1] + cmd[2] * p[0]])       # stance foot velocity
            stroke = dvec * DUTY * T_CYCLE
            n = np.linalg.norm(stroke)
            if n > STROKE_MAX:
                stroke *= STROKE_MAX / n
            if ph[i] < sw:                                   # swing: from the back of the stroke to the front
                u = ph[i] / sw
                out[i, :2] += stroke * (0.5 - u)
                out[i, 2] += LIFT_M * math.sin(math.pi * u)
            else:                                            # stance: front -> back
                u = (ph[i] - sw) / DUTY
                out[i, :2] += stroke * (u - 0.5)
        # body sway away from the swinging leg (feet move towards it in the body frame)
        shift = np.zeros(2)
        for j in range(4):
            x = ((t / T_CYCLE + OFFSETS[j]) % 1.0)
            # weight 1 during swing [0, sw), cosine ramps over 0.1 cycle before and after
            w = 0.0
            if x < sw:
                w = 1.0
            elif x > 1.0 - 0.1:
                w = 0.5 - 0.5 * math.cos(math.pi * (x - 0.9) / 0.1)
            elif x < sw + 0.1:
                w = 0.5 + 0.5 * math.cos(math.pi * (x - sw) / 0.1)
            shift += w * SWAY_M * np.array([math.cos(self.a[j]), math.sin(self.a[j])])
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
