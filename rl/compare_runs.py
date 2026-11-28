#!/usr/bin/env python3
"""Comparison table of eval.json files (rl/eval.py output): tracking error per gait cycle, falls, torque % of rating.
    python3 rl/compare_runs.py rl/runs/scripted_crawl/eval.json rl/runs/scripted_crawl_gentle/eval.json rl/runs/X/eval.json
"""
import json
import sys

import numpy as np


def summary(path):
    ev = json.load(open(path))
    sc = ev["scenarios"]
    errs = []
    for name, s in sc.items():
        cmd = s["command"]
        nv, nw = max(np.hypot(cmd[0], cmd[1]), 0.05), max(abs(cmd[2]), 0.2)
        errs.append(s["v_err_cycle_mps"] / nv + s["wz_err_cycle_rps"] / nw)
    walk = [s for n, s in sc.items() if not n.startswith("stand")]
    tm = {j: np.mean([s["torque_mean_pct"][j] for s in walk]) for j in ("hip_yaw", "hip_pitch", "knee")}
    tx = {j: max(s["max_torque_over_rating"][j] for s in walk) * 100 for j in ("hip_yaw", "hip_pitch", "knee")}
    fpm = sum(s["falls_per_min"] for s in sc.values())
    o90 = float(np.mean([s["share_steps_any_joint_over_90pct"] for s in walk])) * 100
    return ev.get("ckpt", path), float(np.mean(errs)), fpm, tm, tx, sc["forward 0.10 m/s"]["mean_vx"], o90


def main(paths):
    print("| run | mean normalised tracking error per cycle (lower = better) | falls/min (sum) | forward 0.10: vx | "
          "torque % mean, walking (yaw / pitch / knee) | torque % max | walking steps with any joint > 90 % |")
    print("|---|---|---|---|---|---|---|")
    for p in paths:
        name, err, fpm, tm, tx, vx, o90 = summary(p)
        print(f"| {name} | {err:.3f} | {fpm:.1f} | {vx:+.3f} | {tm['hip_yaw']:.0f} / {tm['hip_pitch']:.0f} / {tm['knee']:.0f} | "
              f"{tx['hip_yaw']:.0f} / {tx['hip_pitch']:.0f} / {tx['knee']:.0f} | {o90:.0f} % |")


if __name__ == "__main__":
    main(sys.argv[1:])
