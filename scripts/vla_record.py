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
    ap.add_argument("--out", type=Path)
    ap.add_argument("--world", default="empty")
    ap.add_argument("--index0", type=int, default=0)
    ap.add_argument("--guard", action="store_true", help="exit 0 = start an episode with --seed0; 7 = stop (deadline / disk); "
                    "8 = this seed is outside the teacher's envelope (skip it)")
    ap.add_argument("--summarise", type=Path, help="episodes dir -> --summary json (smoke verdict; exit 0 = pass)")
    ap.add_argument("--summary", type=Path)
    a = ap.parse_args(argv)
    if a.guard:
        import os
        import time
        from gurdy4_core import vla_record as R0
        from gurdy4_flight.vla_demos import MIN_FREE_BYTES, c_free_bytes, teacher_feasible
        dl = float(os.environ.get("VLA_DEADLINE") or 0)
        if dl and time.time() + float(os.environ.get("VLA_EP_EST_S", "120")) > dl:
            print("guard: stop: the deadline is too close")
            return 7
        if c_free_bytes() < MIN_FREE_BYTES:
            print(f"guard: stop: C: free {c_free_bytes() / 1e9:.2f} GB < {MIN_FREE_BYTES / 1e9:.0f} GB")
            return 7
        ok, why = teacher_feasible(R0.episode_plan(a.seed0))
        print(f"guard: seed {a.seed0}: {'ok' if ok else 'outside the teacher envelope'} ({why})")
        return 0 if ok else 8
    if a.summarise:
        from gurdy4_core import vla_export as X0
        from gurdy4_core import vla_record as R0
        from gurdy4_flight.vla_demos import c_free_bytes
        metas = [json.loads(m.read_text()) for m in sorted(a.summarise.glob("*/meta.json"))] if a.summarise.exists() else []
        v = R0.smoke_verdict(a.summarise) if metas else {"pass": False, "successes": 0, "why_not": ["no episodes"]}
        import os
        res = {"test": "vla_demos", "pass": bool(v["pass"]),
               "diag": {"smoke": v, "outcomes": [m["outcome"] for m in metas],
                        "selection": X0.selection_report([a.summarise]) if metas else {},
                        "stopped_by_deadline": os.environ.get("VLA_STOPPED") == "deadline",
                        "stopped_by_disk": os.environ.get("VLA_STOPPED") == "disk", "c_free_gb_end": round(c_free_bytes() / 1e9, 2)}}
        (a.summary or a.summarise.parent / "summary.json").write_text(json.dumps(res, indent=1))
        print(json.dumps(res["diag"]["smoke"]))
        return 0 if res["pass"] else 1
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
                d = record_episode(sess.backend, a.seed0 + k, a.out, a.index0 + k, extra_flags=flags)
                print(d.name, json.loads((d / "meta.json").read_text())["outcome"], flush=True)
    v, rep = R.smoke_verdict(a.out), X.selection_report([a.out])
    (a.out / "verdict.json").write_text(json.dumps({"smoke": v, "selection": rep, "offline": a.offline}, indent=1))
    print("smoke:", json.dumps(v), "\nselection:", json.dumps(rep))
    return 0 if v["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
