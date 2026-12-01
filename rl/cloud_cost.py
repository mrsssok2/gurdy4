#!/usr/bin/env python3
"""Cost projection for scripts/cloud_run_rl_v7.sh from the MEASURED speed test (the trainer's progress.csv).
Same idea as the humanoid project's cloud_cost.py; the shared cloud cap is Rs 1000 (docs/plan.md), minus --spent-inr.

    python rl/cloud_cost.py SPEEDTEST_DIR --price-per-h 0.30 --currency USD --target 60e6 --ckpt-min 30 [--spent-inr 0]

The projection = training hours at the measured steps/s + the DEV eval (every exported checkpoint is scored, ~1.5 min
each on the laptop: an ESTIMATE) + a fixed setup / packing allowance. Exit 1 over the cap (no override), 2 if the speed
test has too few progress rows to measure.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

EVAL_MIN_PER_CKPT = 1.5     # estimate: laptop measurement (rl_v6_dev1), one core per eval
EXTRA_H = 0.25              # estimate: setup, the final eval + GIF, packing


def measured_sps(progress_csv) -> float:
    """Median steps/s of the rows after the first quarter (warm-up: env start, first rollouts). Needs >= 4 rows."""
    rows = [float(r["sps"]) for r in csv.DictReader(open(progress_csv))]
    if len(rows) < 4:
        raise ValueError(f"{progress_csv}: {len(rows)} progress rows, need >= 4 (run the speed test longer)")
    tail = sorted(rows[len(rows) // 4:])
    return tail[len(tail) // 2]


def project(sps, target, price, currency, usd_inr, cap_inr, spent_inr, ckpt_min, cpus=None) -> dict:
    train_h = target / sps / 3600.0
    n_ckpt = math.ceil(train_h * 60.0 / ckpt_min) + 1
    eval_h = n_ckpt * EVAL_MIN_PER_CKPT / 60.0
    total_h = train_h + eval_h + EXTRA_H
    cost = total_h * price
    inr = cost * (usd_inr if currency.upper() == "USD" else 1.0)
    left = cap_inr - spent_inr
    over = inr > left
    L = [f"MEASURED: {sps:,.0f} env steps/s" + (f" on {cpus} CPUs" if cpus else ""),
         f"PROJECTED: {target:,.0f} steps = {train_h:.2f} h training + {n_ckpt} checkpoints x {EVAL_MIN_PER_CKPT} min DEV "
         f"eval = {eval_h:.2f} h (estimate) + {EXTRA_H} h setup / packing (estimate) = {total_h:.2f} h",
         (f"PROJECTED cost: {cost:,.2f} USD = Rs {inr:,.0f} at {price:g} USD/h (1 USD = Rs {usd_inr:g}; pass --usd-inr for "
          "today's rate)" if currency.upper() == "USD" else f"PROJECTED cost: Rs {inr:,.0f} at Rs {price:g}/h") +
         "  (+ the time already used for setup, smoke and this test)",
         f"Shared cloud cap: Rs {cap_inr:,.0f} - Rs {spent_inr:,.0f} spent = Rs {left:,.0f} left"]
    if over:
        L.append(">>> OVER THE SHARED CAP: not starting. Fewer --target-steps, a cheaper box, or ask first. "
                 "DESTROY THE INSTANCE if you are done. <<<")
    return {"sps": sps, "train_h": train_h, "n_ckpt": n_ckpt, "eval_h": eval_h, "total_h": total_h, "inr": inr,
            "over": over, "text": "\n".join(L)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("speedtest_dir")
    ap.add_argument("--price-per-h", type=float, required=True)
    ap.add_argument("--currency", default="USD", choices=["USD", "INR", "usd", "inr"])
    ap.add_argument("--target", type=float, default=60e6)
    ap.add_argument("--usd-inr", type=float, default=93.0)
    ap.add_argument("--cap-inr", type=float, default=1000.0)
    ap.add_argument("--spent-inr", type=float, default=0.0)
    ap.add_argument("--ckpt-min", type=float, default=30.0)
    ap.add_argument("--cpus", type=int, default=None)
    a = ap.parse_args(argv)
    try:
        sps = measured_sps(Path(a.speedtest_dir) / "progress.csv")
    except (OSError, ValueError) as e:
        print(f">>> no speed measurement: {e} <<<")
        return 2
    p = project(sps, a.target, a.price_per_h, a.currency, a.usd_inr, a.cap_inr, a.spent_inr, a.ckpt_min, a.cpus)
    print(p["text"])
    return 1 if p["over"] else 0


if __name__ == "__main__":
    sys.exit(main())
