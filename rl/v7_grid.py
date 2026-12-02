#!/usr/bin/env python3
"""Measure the scripted gentle25 crawl (zero residual) for reward v7 (docs/rl_v7_reward.md step 1): per direction its
capacity (the speed it reaches when asked for more than it can do) and its normalised cycle error at 0.4 / 0.65 / 0.9 of
that capacity. Writes the grid JSON that WalkEnv(reward="v7") loads (env GURDY4_V7_GRID).
--in-env (the fix after rl_v7_dev1, user decision 2026-12-02): the error is measured INSIDE the training env with the
env's own per-cycle scoring (info["cycle_err"], zero residual, fixed command), so a zero residual earns ~0 in training.
    python3 rl/v7_grid.py --out rl/runs/<name>/v7_base_grid.json
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ASK = {"forward": (0.15, 0, 0), "backward": (-0.15, 0, 0), "left": (0, 0.15, 0), "right": (0, -0.15, 0),
       "turn_left": (0, 0, 0.6), "turn_right": (0, 0, -0.6)}
FRACS = (0.4, 0.65, 0.9)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--in-env", action="store_true", help="baseline error from the training env's own cycle scoring")
    a = ap.parse_args(argv)
    import eval as E
    E.REWARD, E.CRAWL = "v4", "gentle25"             # the crawl alone, as v7_verdict.gentle25_score runs it
    cap, err = {}, {}
    for d, ask in ASK.items():
        r = E.run(None, None, ask, a.seconds)
        reached = abs(r["mean_wz"]) if d.startswith("turn") else float(np.hypot(r["mean_vx"], r["mean_vy"]))
        cap[d] = max(reached, 0.01 if not d.startswith("turn") else 0.05)
        pts = []
        for f in FRACS:
            s = f * cap[d]
            cmd = np.array(ask, float) / np.max(np.abs(ask)) * s
            r = E.run(None, None, tuple(cmd), a.seconds)
            e = r["v_err_cycle_mps"] / max(np.hypot(cmd[0], cmd[1]), 0.05) + r["wz_err_cycle_rps"] / max(abs(cmd[2]), 0.2)
            pts.append([float(s), float(e)])
        err[d] = pts
        print(f"{d:10s} capacity {cap[d]:.3f}  err " + "  ".join(f"{p[0]:.3f}:{p[1]:.3f}" for p in pts), flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    if a.in_env:
        err = in_env_errors(cap, a.out, 11.9)       # 12 s episode: windows 4-8 s and 8-12 s
    json.dump({"crawl": "gentle25", "seconds": a.seconds, "capacity": cap, "err": err,
               "err_source": "training env cycle scoring" if a.in_env else "eval.run"}, open(a.out, "w"), indent=2)
    print("grid:", a.out)
    return 0


def in_env_errors(cap: dict, out: str, seconds: float) -> dict:
    """The crawl's error per grid point, scored exactly as WalkEnv(reward="v7") scores a step: mean of info["cycle_err"]
    over a fixed command with a zero residual (a provisional grid carries the capacity; its errors are not used)."""
    prov = out + ".provisional.json"
    json.dump({"crawl": "gentle25", "capacity": cap, "err": {d: [[0.0, 0.0], [1.0, 0.0]] for d in ASK}}, open(prov, "w"))
    os.environ["GURDY4_V7_GRID"] = prov
    from walk_env import WalkEnv
    env = WalkEnv(reward="v7", crawl="gentle25", obs_noise=False)
    err = {}
    for d, ask in ASK.items():
        pts = []
        for f in FRACS:
            s = f * cap[d]
            cmd = np.array(ask, float) / np.max(np.abs(ask)) * s
            env.reset(seed=0, options={"command": cmd})
            vals = []
            for k in range(1, int(seconds / env.dt) + 1):
                if k % env.cmd_steps == 0:
                    env.cyc.reset()                   # as a command change does in training (robot already walking)
                _, _, term, trunc, info = env.step(np.zeros(12))
                if k > env.cmd_steps and info.get("cycle_err") is not None:   # skip the start from rest
                    vals.append(info["cycle_err"])
                if term or trunc:
                    break
            pts.append([float(s), float(np.mean(vals)) if vals else float("nan")])
        err[d] = pts
        print(f"{d:10s} in-env err " + "  ".join(f"{p[0]:.3f}:{p[1]:.3f}" for p in pts), flush=True)
    os.remove(prov)
    return err


if __name__ == "__main__":
    sys.exit(main())
