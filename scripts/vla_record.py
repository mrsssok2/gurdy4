#!/usr/bin/env python3
"""Grasp VLA teacher demos (flag vla_grasp): N episodes with seeds SEED0.. into OUT, then the smoke verdict + the export
selection report. --offline = the numpy robot (CPU; dev smoke). Gazebo: run inside the container through
scripts/vla_record_gazebo.sh (one session, the box re-spawned per episode; lock held by that script).
    .venv/bin/python scripts/vla_record.py --offline --n 10 --seed0 0 --out results/vla_demos/offline_smoke"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--world", default="empty")
    a = ap.parse_args(argv)
    from gurdy4_core import vla_export as X
    from gurdy4_core import vla_record as R
    from gurdy4_flight.vla_demos import record_episode
    a.out.mkdir(parents=True, exist_ok=True)
    flags = {"vla_grasp": True}
    if a.offline:
        from gurdy4_flight.mission_runs import offline_backend
        for k in range(a.n):
            d = record_episode(offline_backend, a.seed0 + k, a.out, k, extra_flags=flags)
            print(d.name, json.loads((d / "meta.json").read_text())["outcome"], flush=True)
    else:
        from gurdy4_flight.ros_robot import RosSession
        with RosSession(world=a.world, rigid=False) as sess:
            for k in range(a.n):
                d = record_episode(sess.backend, a.seed0 + k, a.out, k, extra_flags=flags)
                print(d.name, json.loads((d / "meta.json").read_text())["outcome"], flush=True)
    v, rep = R.smoke_verdict(a.out), X.selection_report([a.out])
    (a.out / "verdict.json").write_text(json.dumps({"smoke": v, "selection": rep, "offline": a.offline}, indent=1))
    print("smoke:", json.dumps(v), "\nselection:", json.dumps(rep))
    return 0 if v["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
