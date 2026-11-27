#!/usr/bin/env python3
"""Knee-servo / leg-geometry trade study (CPU only, offline). Prints markdown tables. Does NOT change robot.yaml:
each variant is a modified copy expanded through the same xacro + checks (gurdy4_core).

Load model (all estimates, calibrated on the 2026-11-27 Gazebo claw runs):
  * a standing foot is friction-locked: besides its vertical load N it can carry a horizontal force up to mu N in any
    direction (the old check assumed none: it gave the knee 45 % of its rating; Gazebo put it at 100 %);
  * worst-case joint torque = N x (horizontal lever + mu x vertical lever) of the foot about the joint axis;
  * 4 feet (statically indeterminate): N = k_uneven x W / 4, k_uneven = 1.5 calibrated so the stand case gives the
    knee torque Gazebo measured (knee_2 at its 0.61 N.m cap while standing, empty robot);
  * one leg lifted (3 feet, determinate): N_i from the CoM position (URDF composite, support-shifted neighbours),
    x k_dyn = 1.2 for the slow pose change (estimate);
  * W includes the 100 g payload (the claw mission stands and re-poses holding the object).
Target: rated torque >= 2 x the worst case, for the knee, at stand AND one-leg-lifted.

    .venv/bin/python scripts/knee_trade_study.py > docs/knee_trade_study_tables.md
"""
import copy
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gurdy4_core.checks import run_checks  # noqa: E402
from gurdy4_core.robot import G, budget, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, leg_q  # noqa: E402

MU = 1.0           # foot friction (Gazebo foot mu; rubber on floor ~0.8-1.0): estimate
K_UNEVEN = 1.5     # estimate, calibrated (see docstring)
K_DYN = 1.2        # estimate
PAYLOAD = 0.1      # kg (flight limit; on the ground while re-posing)
KGCM = 0.0980665   # N.m per kg.cm

# knee servo candidates: torque @ 8.4 V (servo bus), mass, price (USD, retailer listing Nov 2026)
SERVOS = {
    "KST X12-508 (now)": dict(kgcm=6.2, mass=0.020, usd=40, src="datasheet; price retailer (Amain / HeliDirect)"),
    "KST X12-708": dict(kgcm=9.3, mass=0.020, usd=60, src="datasheet (KST tech spec); price retailer (AIFitLab, backordered)"),
    "KST X15-908": dict(kgcm=9.2, mass=0.040, usd=75, src="datasheet (KST X15-908 pdf); price retailer (BuddyRC)"),
    "KST X15-1809": dict(kgcm=24.0, mass=0.045, usd=90, src="datasheet (KST tech spec); price retailer (AIFitLab / reach.dog)"),
}


def variant(cfg0, knee=None, tibia=None, femur=None, finger=None, yaw=None):
    cfg = copy.deepcopy(cfg0)
    if yaw:
        s = SERVOS[yaw]
        cfg["components"]["hip_yaw_servo"]["mass"] = s["mass"]
        cfg["legs"]["effort"]["hip_yaw"] = round(s["kgcm"] * KGCM, 3)
    if knee:
        s = SERVOS[knee]
        cfg["components"]["knee_servo"]["mass"] = s["mass"]
        cfg["legs"]["effort"]["knee"] = round(s["kgcm"] * KGCM, 3)
    if tibia:
        cfg["legs"]["tibia"] = tibia
    if femur:
        cfg["legs"]["femur"] = femur
    if finger:
        cfg["claw"]["finger_length"] = finger
    return cfg


def model_for(cfg):
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(cfg, f)
        p = f.name
    return URDFModel.from_xacro(robot_yaml=p), p


def joint_levers(model, q, i):
    """(horizontal, vertical) lever of foot i about its knee and hip-pitch axes and the hip-yaw axis (world frame)."""
    foot = model.point(f"foot_{i}", q)
    knee = model.point(f"tibia_{i}", q)
    hipp = model.point(f"femur_{i}", q)
    hipy = model.point(f"hip_{i}", q)
    lev = {}
    for name, a in (("knee", knee), ("hip_pitch", hipp)):
        d = foot - a
        lev[name] = (math.hypot(d[0], d[1]), abs(d[2]))
    d = foot - hipy
    lev["hip_yaw"] = (0.0, 0.0, math.hypot(d[0], d[1]))    # yaw: only the friction force x radial lever
    return lev


def torque(N, lev, joint):
    if joint == "hip_yaw":
        return N * MU * lev["hip_yaw"][2]
    h, v = lev[joint]
    return N * (h + MU * v)


def three_foot_loads(feet_xy, com_xy, W):
    """Vertical loads on 3 feet for a CoM (statics: sum F, sum M about x, y)."""
    A = np.vstack([np.ones(3), feet_xy[:, 0], feet_xy[:, 1]])
    return np.linalg.solve(A, W * np.array([1.0, com_xy[0], com_xy[1]]))


def tri_margin(p, tri):
    """Signed distance from p to the nearest edge of triangle tri (> 0 inside)."""
    out = []
    for k in range(3):
        a, b, c = tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(c - a, n) < 0:
            n = -n
        out.append(float(np.dot(p - a, n)))
    return min(out)


def study(cfg, label, support_yaw=0.25):
    model, path = model_for(cfg)
    b = budget(cfg)
    m = b.mass_kg
    W = (m + PAYLOAD) * G
    L = cfg["legs"]
    eff = L["effort"]
    poses = L["poses"]
    res = {"label": label, "mass_g": m * 1000, "tw": b.tw_payload, "hover_min": b.flight_min_payload}
    # stand + land: 4 feet
    worst = {"knee": 0.0, "hip_pitch": 0.0, "hip_yaw": 0.0}
    for pose in ("stand", "land"):
        q = leg_q(poses[pose], L["count"])
        for i in range(L["count"]):
            lev = joint_levers(model, q, i)
            for j in worst:
                worst[j] = max(worst[j], torque(K_UNEVEN * W / 4, lev, j))
    res["stand"] = worst
    # one leg lifted (land pose, the sequence's lift + support shift), every leg in turn
    lw = {"knee": 0.0, "hip_pitch": 0.0, "hip_yaw": 0.0}
    margin = math.inf
    a = [math.radians(x) for x in L["angles_deg"]]
    for i in range(L["count"]):
        qq = [list(poses["land"]) for _ in range(L["count"])]
        for k in ((i - 1) % 4, (i + 1) % 4):
            d = math.atan2(math.sin(a[i] - a[k]), math.cos(a[i] - a[k]))
            qq[k][0] += math.copysign(support_yaw, d)
        qq[i][1] -= 0.2
        qq[i][2] += 0.2
        q = {f"{j}_{n}": qq[n][jj] for n in range(4) for jj, j in enumerate(("hip_yaw", "hip_pitch", "knee"))}
        _, com, _ = model.composite(q, extra=[(PAYLOAD, model.point("claw_tcp", q))])
        sup = [k for k in range(4) if k != i]
        feet = np.array([model.point(f"foot_{k}", q)[:2] for k in sup])
        Ns = three_foot_loads(feet, com[:2], W) * K_DYN
        margin = min(margin, tri_margin(com[:2], feet))
        for N, k in zip(Ns, sup):
            lev = joint_levers(model, q, k)
            for j in lw:
                lw[j] = max(lw[j], torque(max(N, 0.0), lev, j))
    res["lifted"] = lw
    res["lift_margin_m"] = margin
    res["eff"] = dict(eff)
    # landing stability (land pose, 4 feet): tip angle over the nearest adjacent-feet edge
    q = leg_q(poses["land"], L["count"])
    _, com, _ = model.composite(q)
    feet = np.array([model.point(f"foot_{k}", q) for k in range(4)])
    def cross2(u, v):
        return u[0] * v[1] - u[1] * v[0]
    edge = min(abs(cross2(feet[(k + 1) % 4][:2] - feet[k][:2], com[:2] - feet[k][:2])) /
               np.linalg.norm(feet[(k + 1) % 4][:2] - feet[k][:2]) for k in range(4))
    h = com[2] - feet[:, 2].min()
    res["tip_deg"] = math.degrees(math.atan2(edge, h))
    res["foot_radius_m"] = float(np.hypot(*feet[0][:2]))
    chk = {c.name: c for c in run_checks(cfg, model)}
    res["claw_land"] = chk["claw tip above floor (land)"].value
    res["claw_crouch"] = chk["claw reach to floor (crouch)"].value
    res["tall_housing"] = chk["claw housing above floor (tall pose)"].value
    res["checks_failed"] = [c.name for c in chk.values() if not c.ok]
    Path(path).unlink()
    return res


def fmt(r, cost):
    e = r["eff"]
    ks, kl = e["knee"] / r["stand"]["knee"], e["knee"] / r["lifted"]["knee"]
    ok = "**yes**" if ks >= 2 and kl >= 2 else "no"
    return (f"| {r['label']} | {e['knee']:.2f} | {r['stand']['knee']:.2f} / {r['lifted']['knee']:.2f} | "
            f"{ks:.2f}x / {kl:.2f}x | {ok} | {r['mass_g']:.0f} | {r['tw']:.2f} | {r['hover_min']:.1f} | {cost:+.0f} | "
            f"{r['foot_radius_m']:.3f} | {r['tip_deg']:.0f} | {r['lift_margin_m'] * 100:.1f} | {r['claw_land'] * 100:.1f} / "
            f"{r['claw_crouch'] * 100:.1f} / {r['tall_housing'] * 100:.1f} | {', '.join(r['checks_failed']) or '-'} |")


def main():
    cfg0 = load_robot()
    base_usd = SERVOS["KST X12-508 (now)"]["usd"]
    rows = []

    def add(label, cost, **kw):
        rows.append((study(variant(cfg0, **kw), label), cost))
    add("A0 now: X12-508, tibia 0.12", 0)
    for name in ("KST X12-708", "KST X15-908", "KST X15-1809"):
        add(f"A: {name}", 4 * (SERVOS[name]["usd"] - base_usd), knee=name)
    add("A+: X15-1809 knees AND hip yaw", 8 * (90 - base_usd), knee="KST X15-1809", yaw="KST X15-1809")
    add("B1: tibia 0.08 (fingers 0.06)", 0, tibia=0.08)
    add("B2: tibia 0.08, fingers 0.03", 0, tibia=0.08, finger=0.03)
    add("B3: femur 0.06 (narrower, more upright)", 0, femur=0.06)
    add("C1: X12-708 + tibia 0.08, fingers 0.03", 4 * (60 - base_usd), knee="KST X12-708", tibia=0.08, finger=0.03)
    add("C2: X12-708 + tibia 0.06, fingers 0.02", 4 * (60 - base_usd), knee="KST X12-708", tibia=0.06, finger=0.02)
    print("| variant | knee rating N.m | knee worst: stand / 1 leg lifted N.m | margin stand / lifted | >= 2x both | mass g "
          "| T/W (100 g) | hover min (100 g) | servo cost USD | foot radius m | land tip angle deg | 3-foot CoM margin cm "
          "| claw tip land / crouch reach / tall housing cm | offline checks failing |")
    print("|" + "---|" * 14)
    for r, c in rows:
        print(fmt(r, c))
    print()
    print("Other leg joints in the same load model (worst N.m: stand / lifted vs rating):")
    print()
    print("| variant | hip pitch (rating) | hip yaw (rating) |")
    print("|---|---|---|")
    for r, _ in rows:
        e = r["eff"]
        print(f"| {r['label']} | {r['stand']['hip_pitch']:.2f} / {r['lifted']['hip_pitch']:.2f} ({e['hip_pitch']:.2f}) | "
              f"{r['stand']['hip_yaw']:.2f} / {r['lifted']['hip_yaw']:.2f} ({e['hip_yaw']:.2f}) |")
    print()
    for sy in (0.0, 0.25, 0.4):
        r = study(variant(cfg0, knee="KST X15-1809"), f"X15-1809, support yaw {sy}", support_yaw=sy)
        print(f"* support yaw {sy:.2f} rad (X15-1809 knees): knee lifted {r['lifted']['knee']:.2f} N.m, hip yaw lifted "
              f"{r['lifted']['hip_yaw']:.2f} N.m, 3-foot CoM margin {r['lift_margin_m'] * 100:.1f} cm")


if __name__ == "__main__":
    main()
