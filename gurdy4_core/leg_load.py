"""Leg kinematics (FK / numeric IK per leg) and the friction-aware static leg-load model (pure numpy).

Load model (estimates; calibrated on the 2026-11-27 Gazebo claw runs, docs/knee_trade_study.md):
  * RADIAL preload: a planted foot can be friction-locked with a horizontal force up to mu N (legs splay under load).
    It loads the knee and hip pitch: torque = N x (horizontal lever + mu x vertical lever). Calibrated: standing,
    k_uneven 1.5 x W/4 reproduces the Gazebo knee at its 0.61 N.m cap.
  * TANGENTIAL load (twist about the hip-yaw axis) = k_t x mu N x radial lever. k_t = 1 when that loaded foot is
    yawed while planted (it SLIDES: full friction, physics). k_t = K_T_HOLD = 0.2 otherwise (estimate: servo tracking
    error / IK error lets a planted foot creep). Gazebo standing: hip-yaw position errors ~0.0003 rad, i.e. ~0.
  * one leg lifted: 3-foot statics for the vertical loads x K_DYN 1.2 (estimate).
"""
from __future__ import annotations

import math

import numpy as np

from .robot import G
from .urdf_model import leg_q

MU = 1.0
K_UNEVEN = 1.5
K_DYN = 1.2
K_T_HOLD = 0.2
JOINTS = ("hip_yaw", "hip_pitch", "knee")


class LegKin:
    """FK / IK of each leg's foot in the BODY frame (URDF model)."""

    def __init__(self, model, n_legs=4):
        self.model, self.n = model, n_legs

    def _q(self, i, ql):
        q = {f"{j}_{k}": 0.0 for k in range(self.n) for j in JOINTS}
        for j, v in zip(JOINTS, ql):
            q[f"{j}_{i}"] = float(v)
        return q

    def foot(self, i, ql):
        return np.asarray(self.model.point(f"foot_{i}", self._q(i, ql)), float)

    def ik(self, i, target, seed, iters=12, eps=1e-5):
        q = np.array(seed, float)
        for _ in range(iters):
            f = self.foot(i, q)
            e = np.asarray(target, float) - f
            if np.linalg.norm(e) < 1e-6:
                break
            J = np.zeros((3, 3))
            for k in range(3):
                dq = q.copy()
                dq[k] += eps
                J[:, k] = (self.foot(i, dq) - f) / eps
            q = q + np.linalg.lstsq(J, e, rcond=None)[0]
        return [float(v) for v in q]


def joint_levers(model, q, i):
    foot = model.point(f"foot_{i}", q)
    out = {}
    for name, link in (("knee", f"tibia_{i}"), ("hip_pitch", f"femur_{i}")):
        d = foot - model.point(link, q)
        out[name] = (math.hypot(d[0], d[1]), abs(d[2]))
    d = foot - model.point(f"hip_{i}", q)
    out["hip_yaw"] = math.hypot(d[0], d[1])
    return out


def torques(N, lev, k_t):
    return {"knee": N * (lev["knee"][0] + MU * lev["knee"][1]),
            "hip_pitch": N * (lev["hip_pitch"][0] + MU * lev["hip_pitch"][1]),
            "hip_yaw": k_t * MU * N * lev["hip_yaw"]}


def three_foot_loads(feet_xy, com_xy, W):
    A = np.vstack([np.ones(3), feet_xy[:, 0], feet_xy[:, 1]])
    return np.linalg.solve(A, W * np.array([1.0, com_xy[0], com_xy[1]]))


def tri_margin(p, tri):
    out = []
    for k in range(3):
        a, b, c = tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(c - a, n) < 0:
            n = -n
        out.append(float(np.dot(p - a, n)))
    return min(out)


def _qdict(qq):
    return {f"{j}_{n}": qq[n][k] for n in range(len(qq)) for k, j in enumerate(JOINTS)}


def stand_loads(model, cfg, W, poses=("stand", "land")):
    L = cfg["legs"]
    worst = dict.fromkeys(JOINTS, 0.0)
    for pose in poses:
        q = leg_q(L["poses"][pose], L["count"])
        for i in range(L["count"]):
            for j, t in torques(K_UNEVEN * W / 4, joint_levers(model, q, i), K_T_HOLD).items():
                worst[j] = max(worst[j], t)
    return worst


def lifted_configs(model, cfg, mode="body_shift", support_yaw=0.25, shift_m=0.03, lift=0.2, pose="land"):
    """For each lifted leg i: (i, joint config 4 x 3, set of legs whose planted foot slides)."""
    L = cfg["legs"]
    n = L["count"]
    base = [list(L["poses"][pose]) for _ in range(n)]
    kin = LegKin(model, n)
    a = [math.radians(x) for x in L["angles_deg"]]
    out = []
    for i in range(n):
        qq = [list(q) for q in base]
        sliding = set()
        if mode == "support_yaw":
            for k in ((i - 1) % n, (i + 1) % n):
                d = math.atan2(math.sin(a[i] - a[k]), math.cos(a[i] - a[k]))
                qq[k][0] += math.copysign(support_yaw, d)
                sliding.add(k)
        elif mode == "body_shift":
            s = -shift_m * np.array([math.cos(a[i]), math.sin(a[i]), 0.0])      # body moves away from leg i
            for k in range(n):
                qq[k] = kin.ik(k, kin.foot(k, qq[k]) - s, qq[k])                # feet stay put in the world
        qq[i][1] -= lift
        qq[i][2] += lift
        out.append((i, qq, sliding))
    return out


def lifted_loads(model, cfg, W, payload_kg=0.0, **kw):
    worst = dict.fromkeys(JOINTS, 0.0)
    margin = math.inf
    for i, qq, sliding in lifted_configs(model, cfg, **kw):
        q = _qdict(qq)
        extra = [(payload_kg, model.point("claw_tcp", q))] if payload_kg else []
        _, com, _ = model.composite(q, extra=extra)
        sup = [k for k in range(cfg["legs"]["count"]) if k != i]
        feet = np.array([model.point(f"foot_{k}", q)[:2] for k in sup])
        Ns = three_foot_loads(feet, com[:2], W) * K_DYN
        margin = min(margin, tri_margin(com[:2], feet))
        for N, k in zip(Ns, sup):
            kt = 1.0 if k in sliding else K_T_HOLD
            for j, t in torques(max(N, 0.0), joint_levers(model, q, k), kt).items():
                worst[j] = max(worst[j], t)
    return worst, margin


def margins(model, cfg, payload_kg=0.1, mode="body_shift", **kw):
    from .robot import total_mass
    W = (total_mass(cfg) + payload_kg) * G
    eff = cfg["legs"]["effort"]
    st = stand_loads(model, cfg, W)
    li, m = lifted_loads(model, cfg, W, payload_kg, mode=mode, **kw)
    return {j: {"stand_nm": st[j], "lifted_nm": li[j], "rating_nm": eff[j], "stand_x": eff[j] / st[j],
                "lifted_x": eff[j] / li[j] if li[j] > 0 else math.inf} for j in JOINTS}, m
