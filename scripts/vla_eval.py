#!/usr/bin/env python3
"""Grasp VLA eval (flag vla_grasp; rule in docs/vla_plan.md, fixed before any run). Both controllers on the same cases.
  --list SET RUNS            episode lines "k run case_id controller" (order: run, case, controllers alternating per case)
  --episode K SET RUNS       run episode K (one fresh Gazebo stack per episode, or --offline) -> append to OUT/tries.jsonl
  --guard                    exit 0 go / 7 stop (deadline VLA_DEADLINE, C: free < 3 GB)
  --report OUT SET RUNS      totals per controller + the verdict by the pre-registered rule -> OUT/report.{json,md}
SET: dev (config/vla_grasp_dev.yaml, 2 cases, not held-out) | heldout (vla_grasp_heldout_v1.yaml: sha256 must equal
EXPECT_SHA; the suite is read only by this program, never printed). VLA_URL = the policy server."""
import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))
CFG = ROOT / "ros2_ws/src/gurdy4_modes/config"
SETS = {"dev": CFG / "vla_grasp_dev.yaml", "heldout": CFG / "vla_grasp_heldout_v1.yaml",
        "heldout_v2": CFG / "vla_grasp_heldout_v2.yaml"}
SHAS = {"heldout": "c3294abf78048743f22f570580cf5ccb0faff3618645caed40472a3d7524b688",           # v1: SPENT 2026-12-04
        "heldout_v2": "1872b04250f1d53920d9fab41a1bf3c20a787df00c10847311f1815a4a913b18"}
E2E_SETS = {"dev", "heldout_v2"}            # round 2: + the end-to-end claw mission, x1 per case per controller
CTRLS = ("scripted", "vla")


def cases(set_name):
    p = SETS[set_name]
    if set_name in SHAS:
        sha = hashlib.sha256(p.read_bytes()).hexdigest()
        if sha != os.environ.get("EXPECT_SHA", SHAS[set_name]):
            raise SystemExit(f"REFUSED: held-out sha256 {sha[:12]}.. != expected")
        from gurdy4_core.vla_heldout import check
        n, errs = check(p)
        if errs:
            raise SystemExit(f"REFUSED: suite does not validate ({len(errs)} errors)")
    return yaml.safe_load(p.read_text())["cases"]


def episodes(set_name, runs):
    """(k, run, case id, controller, kind): `runs` grasp runs, then (round-2 sets) one end-to-end run (labelled run e1)."""
    out, k = [], 0
    cs = cases(set_name)
    plan = [(r, "grasp") for r in range(1, runs + 1)] + ([("e1", "e2e")] if set_name in E2E_SETS else [])
    for j, (r, kind) in enumerate(plan):
        for i, c in enumerate(cs):
            order = CTRLS if (i + j) % 2 == 0 else CTRLS[::-1]
            for ctrl in order:
                out.append((k, r, c["id"], ctrl, kind))
                k += 1
    return out


# ------------------------------------------------------------------ the pre-registered rule (docs/vla_plan.md)
def verdict(rows, n_cases, runs, e2e=None):
    """docs/vla_plan.md (rule unchanged; written again for round 2 before the run). Grasp totals over the `runs` grasp runs;
    the end-to-end criterion from the e2e episodes (when the set has them: e2e=True, or any e2e row)."""
    grasp = [x for x in rows if x.get("kind", "grasp") == "grasp"]
    ends = [x for x in rows if x.get("kind") == "e2e"]
    e2e = bool(ends) if e2e is None else e2e
    tot = {c: {"tries": 0, "success": 0, "knocked_over": 0, "dropped": 0, "false_secured": 0, "held_tilted": 0, "errors": 0,
               "per_run": {}, "e2e_tries": 0, "e2e_success": 0, "e2e_dropped_in_air": 0} for c in CTRLS}
    ms = []
    for x in grasp:
        t = tot[x["controller"]]
        t["tries"] += 1
        t["errors"] += x["outcome"] == "error"
        t["success"] += x["outcome"] == "success"
        for k in ("knocked_over", "dropped", "false_secured", "held_tilted"):
            t[k] += bool(x.get(k))
        t["per_run"][str(x.get("run"))] = t["per_run"].get(str(x.get("run")), 0) + (x["outcome"] == "success")
        ms += x.get("vla_ms") or []
    for x in ends:
        t = tot[x["controller"]]
        t["e2e_tries"] += 1
        t["errors"] += x["outcome"] == "error"
        t["e2e_success"] += x["outcome"] == "success"
        t["e2e_dropped_in_air"] += int(x.get("dropped_in_air") or 0) > 0
        ms += x.get("vla_ms") or []
    ms.sort()
    p95 = ms[int(0.95 * (len(ms) - 1))] if ms else None
    s, v = tot["scripted"], tot["vla"]
    checks = {"complete": all(t["tries"] == n_cases * runs for t in tot.values())
              and (not e2e or all(t["e2e_tries"] == n_cases for t in tot.values())),
              "success_not_lower": v["success"] >= s["success"],
              "knocked_not_higher": v["knocked_over"] <= s["knocked_over"],
              "dropped_not_higher": v["dropped"] <= s["dropped"],
              "false_secured_not_higher": v["false_secured"] <= s["false_secured"],
              "rate_10hz_p95_le_100ms": p95 is not None and p95 <= 100.0}
    if e2e:
        checks["e2e_success_not_lower"] = v["e2e_success"] >= s["e2e_success"]
        checks["e2e_dropped_in_air_not_higher"] = v["e2e_dropped_in_air"] <= s["e2e_dropped_in_air"]
    ok = all(checks.values())
    if ok and e2e:
        word = "VLA NOT WORSE on every criterion incl. the end-to-end claw mission: it may replace the scripted grasp (user decision)"
    elif ok:
        word = ("VLA NOT WORSE on the grasp: candidate only; the end-to-end claw mission criterion is NOT RUN, so the scripted "
                "grasp stays until it is")
    else:
        word = "SCRIPTED GRASP STAYS (the VLA fails at least one criterion)"
    return {"totals": tot, "vla_ms": {"n": len(ms), "p50": ms[len(ms) // 2] if ms else None, "p95": p95},
            "checks": checks, "verdict": word}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", nargs=2, metavar=("SET", "RUNS"))
    ap.add_argument("--episode", nargs=3, metavar=("K", "SET", "RUNS"))
    ap.add_argument("--report", nargs=3, metavar=("OUT", "SET", "RUNS"))
    ap.add_argument("--guard", action="store_true")
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--world", default="empty")
    a = ap.parse_args(argv)
    if a.guard:
        from gurdy4_flight.vla_demos import MIN_FREE_BYTES, c_free_bytes
        dl = float(os.environ.get("VLA_DEADLINE") or 0)
        if dl and time.time() + float(os.environ.get("VLA_EP_EST_S", "150")) > dl:
            print("guard: stop: deadline")
            return 7
        if c_free_bytes() < MIN_FREE_BYTES:
            print("guard: stop: C: disk")
            return 7
        return 0
    if a.list:
        for e in episodes(a.list[0], int(a.list[1])):
            print(*e)
        return 0
    if a.episode:
        k, set_name, runs = int(a.episode[0]), a.episode[1], int(a.episode[2])
        _, run, cid, ctrl, kind = episodes(set_name, runs)[k]
        case = next(c for c in cases(set_name) if c["id"] == cid)
        from gurdy4_flight.vla_grasp import VLAClient, run_case
        client = VLAClient(os.environ.get("VLA_URL", "http://gurdy4_vla_server:18777")) if ctrl == "vla" else None
        os.environ["VLA_RUN"] = str(run)
        if a.offline:
            from gurdy4_flight.mission_runs import offline_backend
            rec = run_case(offline_backend, case, ctrl, client, kind=kind)
        else:
            from gurdy4_flight.ros_robot import RosSession
            with RosSession(world=a.world, rigid=False) as sess:
                rec = run_case(sess.backend, case, ctrl, client, kind=kind)
        rec.update({"k": k, "set": set_name})
        a.out.mkdir(parents=True, exist_ok=True)
        with open(a.out / "tries.jsonl", "a") as f:
            f.write(json.dumps(rec) + "\n")
        print(json.dumps({x: rec.get(x) for x in ("k", "run", "case", "controller", "outcome", "detail")}))
        return 0
    if a.report:
        out, set_name, runs = Path(a.report[0]), a.report[1], int(a.report[2])
        rows = [json.loads(x) for x in (out / "tries.jsonl").read_text().splitlines() if x.strip()] \
            if (out / "tries.jsonl").exists() else []
        v = verdict(rows, len(cases(set_name)), runs, e2e=set_name in E2E_SETS)
        (out / "report.json").write_text(json.dumps(v, indent=1))
        lines = [f"# grasp VLA eval ({set_name}, {runs} run(s)): {v['verdict']}", "",
                 "| controller | grasp tries | success (per run) | knocked over (pre-close) | dropped | false secured | held tilted > 30 deg | e2e success | e2e dropped in air | errors |",
                 "|---|---|---|---|---|---|---|---|---|---|"]
        for c, t in v["totals"].items():
            lines.append(f"| {c} | {t['tries']} | {t['success']} ({', '.join(f'{k}: {n}' for k, n in sorted(t['per_run'].items()))}) | "
                         f"{t['knocked_over']} | {t['dropped']} | {t['false_secured']} | {t['held_tilted']} | "
                         f"{t['e2e_success']}/{t['e2e_tries']} | {t['e2e_dropped_in_air']} | {t['errors']} |")
        lines += ["", f"VLA latency ms: {v['vla_ms']}", "", "| check | ok |", "|---|---|"] + \
                 [f"| {k} | {'yes' if ok else '**NO**'} |" for k, ok in v["checks"].items()]
        (out / "report.md").write_text("\n".join(lines) + "\n")
        print("\n".join(lines))
        return 0
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
