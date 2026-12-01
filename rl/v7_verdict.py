#!/usr/bin/env python3
"""DEV verdict of an RL gait run against the scripted gentle25 crawl (docs/plan.md: v7 "must beat gentle25").

    python rl/v7_verdict.py --run <name>        # after: python rl/eval.py --run <name> --pick --exports

Both sides use rl/eval.py's pick metric: the mean normalised per-gait-cycle tracking error over its 6 scenarios (15 s
each, deterministic) + falls per minute summed. PASS = a LOWER error than gentle25 AND no more falls. Torque is
reported by eval.json, not judged here. DEV only: a held-out evaluation is a separate, later step.
Writes rl/runs/<name>/verdict.json.
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def verdict(best: dict, base: dict) -> dict:
    ok = best["mean_norm_err"] < base["mean_norm_err"] and best["falls_per_min_sum"] <= base["falls_per_min_sum"]
    return {"verdict": "PASS" if ok else "FAIL", "set": "DEV", "best": best, "gentle25": base,
            "rule": "lower mean normalised cycle error than scripted gentle25 and no more falls"}


def gentle25_score() -> dict:
    """eval.py's pick metric for the scripted gentle25 crawl alone (zero residual), as eval.py --scripted runs it."""
    import eval as E
    E.REWARD, E.CRAWL = "v4", "gentle25"
    errs, fpm = [], 0.0
    for _, cmd, _ in E.SCENARIOS:
        r = E.run(None, None, cmd, 15.0)
        errs.append(r["v_err_cycle_mps"] / max(np.hypot(cmd[0], cmd[1]), 0.05) + r["wz_err_cycle_rps"] / max(abs(cmd[2]), 0.2))
        fpm += r["falls_per_min"]
    return {"mean_norm_err": float(np.mean(errs)), "falls_per_min_sum": float(fpm)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True)
    a = ap.parse_args(argv)
    rd = os.path.join(HERE, "runs", a.run)
    ev = json.load(open(os.path.join(rd, "eval.json")))
    best = {k: ev["pick"][0][k] for k in ("ckpt", "mean_norm_err", "falls_per_min_sum")}
    v = verdict(best, gentle25_score())
    json.dump(v, open(os.path.join(rd, "verdict.json"), "w"), indent=2)
    print(f"{v['verdict']} (DEV): best {best['ckpt']} error {best['mean_norm_err']:.3f}, falls/min {best['falls_per_min_sum']:.1f} "
          f"vs gentle25 {v['gentle25']['mean_norm_err']:.3f}, {v['gentle25']['falls_per_min_sum']:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
