#!/usr/bin/env python3
"""Score the scripted crawls (zero residual) on the re-scoped DEV eval (rl/dev_eval.py, scenarios inside the crawl grid's
capacity), with eval.py's pick metric per scenario. Run BEFORE any trial on that eval (user decision 2026-12-02).
    python3 rl/rescore_crawls.py --grid rl/runs/<name>/v7_base_grid.json --out rl/runs/<name>/crawls_rescored.json
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--grid", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    import eval as E
    from dev_eval import grid_scenarios
    scen = grid_scenarios(json.load(open(a.grid)))
    out = {"scenarios": [[n, list(c)] for n, c, _ in scen]}
    for crawl in ("gentle", "gentle25"):
        E.REWARD, E.CRAWL = "v4", crawl
        per, fpm = {}, 0.0
        for name, cmd, _ in scen:
            r = E.run(None, None, cmd, 15.0)
            per[name] = r["v_err_cycle_mps"] / max(np.hypot(cmd[0], cmd[1]), 0.05) + r["wz_err_cycle_rps"] / max(abs(cmd[2]), 0.2)
            fpm += r["falls_per_min"]
        out[crawl] = {"mean_norm_err": float(np.mean(list(per.values()))), "falls_per_min_sum": fpm, "per_scenario": per}
        print(f"{crawl:9s} mean {out[crawl]['mean_norm_err']:.3f} falls/min {fpm:.1f}  " +
              "  ".join(f"{k.split(' ')[0]} {v:.3f}" for k, v in per.items()), flush=True)
    json.dump(out, open(a.out, "w"), indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
