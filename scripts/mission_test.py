#!/usr/bin/env python3
"""Mission tests: mode_switch (walk -> fly -> walk + an aborted flight) and claw (fly -> land over a box -> grab ->
fly back -> release). Scenario + thresholds: ros2_ws/src/gurdy4_modes/config/mission_tests.yaml.

    scripts/mission_test.py --mission mode_switch --offline      # numpy model, seconds (NOT a Gazebo result)
    scripts/mission_test.py --mission claw --out DIR             # Gazebo (inside the container, via the .sh)

Outputs in --out: summary.json, summary.md. Exit 0 PASS, 1 FAIL, 2 error. The flags these missions need are turned
on for the run only (config/flags.yaml stays all-off).
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))

from gurdy4_flight.mission_runs import effective_run_flags, heldout_label, offline_backend, run_brain_e2e, run_claw, run_landing_abort, run_landing_check, run_mode_switch, run_vln, run_vln_fetch, run_vlm_frames, run_walk, run_wind_hold, summary_md  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mission", choices=["mode_switch", "claw", "walk", "vln", "brain", "landing", "landing_abort", "wind", "vln_fetch", "vlm_frames", "vla_demos", "vla_eval", "web"], required=True)
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--world", default="empty")
    a = ap.parse_args(argv)
    out = a.out or ROOT / "results" / f"{a.mission}_test" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    run = {"mode_switch": run_mode_switch, "claw": run_claw, "walk": run_walk, "vln": run_vln, "brain": run_brain_e2e, "landing": run_landing_check,
           "landing_abort": run_landing_abort, "wind": run_wind_hold, "vln_fetch": run_vln_fetch, "vlm_frames": run_vlm_frames, "vla_demos": __import__("gurdy4_flight.vla_demos", fromlist=["x"]).run_vla_demos,
           "vla_eval": __import__("gurdy4_flight.vla_grasp", fromlist=["x"]).run_eval_dry,
           "web": __import__("gurdy4_web.check", fromlist=["x"]).run_web_dry}[a.mission]
    if a.mission in ("landing", "vlm_frames", "vla_demos"):     # crops / episodes are kept next to the summary
        import functools
        run = functools.partial(run, out_dir=out)
    import os
    extra = {f: True for f in os.environ.get("GURDY4_RUN_FLAGS", "").replace(",", " ").split()}   # this run only
    if a.offline:
        res, backend = run(offline_backend, extra_flags=extra), "offline numpy model (NOT Gazebo)"
    else:
        from gurdy4_flight.ros_robot import RosSession
        with RosSession(world=a.world, rigid=(a.mission in ("mode_switch", "vln", "landing", "landing_abort", "wind", "vlm_frames"))) as sess:   # claw: joint_ctrl legs
            res, backend = run(sess.backend, extra_flags=extra), "Gazebo"
    res["run_flags"], res["run_flags_extra"] = effective_run_flags(extra), sorted(extra)
    res["heldout"] = heldout_label()
    res["backend"] = backend
    for name, e in res["episodes"].items():                     # per-sample traces next to the summary
        tr = e.pop("_trace", None)
        if tr:
            (out / f"trace_{name}.csv").write_text(tr)
    (out / "summary.json").write_text(json.dumps(res, indent=2, default=str))
    md = summary_md(res)
    (out / "summary.md").write_text(md)
    print(md)
    print(f"results: {out}")
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as e:  # noqa: BLE001  (setup errors: exit 2 with the reason)
        import traceback
        traceback.print_exc()
        print(f"ERROR: {e}")
        sys.exit(2)
