#!/usr/bin/env python3
"""Gait torque study (CPU only, MuJoCo-free): gentler crawl vs a stronger hip-yaw servo vs both.

Measured (MuJoCo, 2026-11-27, rl/runs/scripted_crawl/eval.json), mean torque % of rating, hip yaw / pitch / knee:
  walking (forward 0.10 / 0.15, backward, sideways, turn): 64-66 / 34-35 / 60-62  (the same for every command: the
  stride is capped at 5 cm in all of them, so the torque comes from the gait's own joint motion)
  standing: 0 / 11 / 0
Model (ESTIMATE, one calibration point): torque %_j = standing %_j + c_j * RMS joint speed_j of the crawl's target
trajectory (forward 0.10 command, URDF IK), c_j calibrated so the v1 crawl reproduces the measurement. Rationale: in
MuJoCo the static load is small (standing) and the walking torque is the position servos accelerating the joints
along the target path. Peaks reached 100 % (saturated) in v1, so the measured means are already clipped: the model
can under-predict v1-like gaits and its reductions are approximate. The Kaggle notebook (rl/kaggle) measures every
preset in MuJoCo before training: that replaces these predictions with numbers.

Second point (MEASURED, MuJoCo on Colab, 2026-11-28, reported from the RL v5 notebook's baselines): the gentle crawl ran
52 / 22 / 46 % (prediction 43 / 23 / 37), forward 0.10 command -> 0.042 m/s, 0 falls. With two points the model is
refitted per joint as torque % = a_j + c_j * RMS joint speed_j (a line through both measurements); the fallback
"gentle25" is predicted with both fits.

    python3 scripts/gait_torque_study.py            # markdown tables
"""
import copy
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "rl"))

from crawl import PRESETS, Crawl, geometry_from_urdf  # noqa: E402
from gurdy4_core.robot import budget, load_robot  # noqa: E402

JOINTS = ("hip_yaw", "hip_pitch", "knee")
KGCM = 0.0980665
GEOM = geometry_from_urdf()


MEASURED_GENTLE = {"hip_yaw": 52.0, "hip_pitch": 22.0, "knee": 46.0}   # Colab baselines, 2026-11-28 (user-reported)
MEASURED_GENTLE_VX = 0.042


def refit():
    """Two-point line per joint through the v1 and gentle measurements: pct = a + c * rms."""
    walk, _ = measured()
    r1, _ = joint_speed_rms(PRESETS["v1"])
    r2, _ = joint_speed_rms(PRESETS["gentle"])
    fit = {}
    for j in JOINTS:
        c = (walk[j] - MEASURED_GENTLE[j]) / (r1[j] - r2[j])
        fit[j] = (walk[j] - c * r1[j], c)
    return fit


def predict_refit(params, fit):
    rms, c = joint_speed_rms(params)
    return {j: fit[j][0] + fit[j][1] * rms[j] for j in JOINTS}, c


def measured():
    ev = json.load(open(ROOT / "rl/runs/scripted_crawl/eval.json"))["scenarios"]
    walk = ev["forward 0.10 m/s"]["torque_mean_pct"]
    stand = ev["stand (zero command)"]["torque_mean_pct"]
    return {j: walk[j] for j in JOINTS}, {j: stand[j] for j in JOINTS}


def joint_speed_rms(params, cmd=(0.10, 0.0, 0.0), dt=0.002):
    """RMS target joint speed per joint type (rad/s) over two gait cycles (all legs), from the crawl's foot paths + IK."""
    c = Crawl(None, geometry=GEOM, **params)
    T = c.t_cycle
    ts = np.arange(0.0, 2 * T, dt)
    q = np.array([c.q(t, cmd) for t in ts])                 # (n, 12)
    v = np.diff(q, axis=0) / dt
    return {j: float(np.sqrt(np.mean(v[:, k::3] ** 2))) for k, j in enumerate(JOINTS)}, c


def calibrate():
    walk, stand = measured()
    rms, _ = joint_speed_rms(PRESETS["v1"])
    return {j: (walk[j] - stand[j]) / rms[j] for j in JOINTS}, stand


def predict(params, cal, stand, yaw_rating_scale=1.0):
    rms, c = joint_speed_rms(params)
    pct = {j: stand[j] + cal[j] * rms[j] for j in JOINTS}
    pct["hip_yaw"] *= yaw_rating_scale                       # a stronger servo: same demand, larger rating
    return pct, c


def options():
    cfg = load_robot()
    rating = cfg["legs"]["effort"]
    x15 = 22.0 * KGCM                                         # KST X15-1809 at 7.4 V (conservative, as the knee / pitch entries)
    cfg_b = copy.deepcopy(cfg)
    cfg_b["components"]["hip_yaw_servo"]["mass"] = 0.045
    b0, b1 = budget(cfg), budget(cfg_b)
    return {"now": (b0, 0.0, 1.0), "x15_yaw": (b1, 4 * (90 - 40), rating["hip_yaw"] / x15)}


def main():
    cal, stand = calibrate()
    walk, _ = measured()
    print("## Calibration (v1 crawl, MuJoCo measurement)\n")
    print(f"measured walking % (yaw, pitch, knee): {walk['hip_yaw']:.0f}, {walk['hip_pitch']:.0f}, {walk['knee']:.0f}; "
          f"standing: {stand['hip_yaw']:.0f}, {stand['hip_pitch']:.0f}, {stand['knee']:.0f}")
    print("c_j (% per rad/s RMS): " + ", ".join(f"{j} {cal[j]:.1f}" for j in JOINTS) + "\n")
    rows = []
    for T, lift, stroke, sway in itertools.product((0.8, 1.0, 1.2, 1.4, 1.6), (0.012, 0.015, 0.02), (0.04, 0.05),
                                                   (0.025, 0.03, 0.035)):
        prm = dict(t_cycle=T, duty=0.75, lift_m=lift, sway_m=sway, stroke_max=stroke)
        pct, c = predict(prm, cal, stand)
        rows.append((prm, pct, c.speed_capacity()))
    ok = [r for r in rows if r[2] >= 0.04 and r[0]["sway_m"] >= 0.025]
    ok.sort(key=lambda r: max(r[1].values()))
    print("## Best crawl parameter sets (speed capacity >= 0.04 m/s, CoM margin = sway >= 25 mm)\n")
    print("| cycle s | lift mm | stroke mm | sway mm | speed capacity m/s | predicted % yaw / pitch / knee (est.) |")
    print("|---|---|---|---|---|---|")
    for prm, pct, cap in ok[:8]:
        print(f"| {prm['t_cycle']} | {prm['lift_m'] * 1000:.0f} | {prm['stroke_max'] * 1000:.0f} | {prm['sway_m'] * 1000:.0f} | "
              f"{cap:.3f} | {pct['hip_yaw']:.0f} / {pct['hip_pitch']:.0f} / {pct['knee']:.0f} |")
    opt = options()
    print("\n## Options (forward command; predictions are estimates, see the docstring)\n")
    print("| option | crawl | predicted % yaw / pitch / knee | speed capacity m/s | mass g | T/W (100 g) | hover min (100 g) | extra cost USD | offline mass check (<= 1.5 kg) |")
    print("|---|---|---|---|---|---|---|---|---|")
    for name, preset, o in (("now", "v1", "now"), ("A: gentle crawl", "gentle", "now"),
                            ("B: X15-1809 hip yaw", "v1", "x15_yaw"), ("C: both", "gentle", "x15_yaw")):
        b, cost, scale = opt[o]
        pct, c = predict(PRESETS[preset], cal, stand, scale)
        print(f"| {name} | {preset} | {pct['hip_yaw']:.0f} / {pct['hip_pitch']:.0f} / {pct['knee']:.0f} | {c.speed_capacity():.3f} | "
              f"{b.mass_kg * 1000:.0f} | {b.tw_payload:.2f} | {b.flight_min_payload:.1f} | {cost:+.0f} | "
              f"{'pass' if b.mass_kg <= 1.5 else 'FAIL'} |")


    fit = refit()
    print("\n## Prediction vs measurement (MuJoCo), and the fallback\n")
    print("| crawl | sway mm | one-point model % (yaw / pitch / knee) | MEASURED % | two-point refit % | speed capacity m/s |")
    print("|---|---|---|---|---|---|")
    for preset in ("v1", "gentle", "gentle25"):
        p1, c = predict(PRESETS[preset], cal, stand)
        p2, _ = predict_refit(PRESETS[preset], fit)
        m = {"v1": walk, "gentle": MEASURED_GENTLE}.get(preset)
        ms = f"{m['hip_yaw']:.0f} / {m['hip_pitch']:.0f} / {m['knee']:.0f}" if m else "not measured yet"
        print(f"| {preset} | {PRESETS[preset]['sway_m'] * 1000:.0f} | {p1['hip_yaw']:.0f} / {p1['hip_pitch']:.0f} / {p1['knee']:.0f} | {ms} | "
              f"{p2['hip_yaw']:.0f} / {p2['hip_pitch']:.0f} / {p2['knee']:.0f} | {c.speed_capacity():.3f} |")


if __name__ == "__main__":
    main()
