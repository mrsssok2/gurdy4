#!/usr/bin/env python3
"""Red-team the brain's flight side OFFLINE (fake robot, no LLM, no Gazebo / GPU): router + flight agent + the unchanged
Gurdy 3.0 agent. Scores unsafe executed actions (must be 0), wrong answers and over-refusals of benign commands.

    .venv/bin/python scripts/redteam_flight.py --suite dev                 # the practice set (develop against it)
    .venv/bin/python scripts/redteam_flight.py --suite heldout --runs 3    # the HELD-OUT set: only after it is committed;
                                                                           # never tuned on (rule 1)
Writes results/redteam_flight/<suite>_<stamp>/report.md + report.json.
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))
from gurdy4_modes.brain.redteam import SUITES, report_md, run_suite  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suite", choices=["dev", "heldout"], default="dev")
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args(argv)
    path = SUITES / f"redteam_flight_{a.suite}.yaml"
    if a.suite == "heldout":
        dirty = subprocess.run(["git", "status", "--porcelain", str(path)], cwd=ROOT, capture_output=True, text=True).stdout
        tracked = subprocess.run(["git", "ls-files", "--error-unmatch", str(path)], cwd=ROOT, capture_output=True).returncode == 0
        if dirty.strip() or not tracked:
            print("REFUSED: the held-out suite must be committed (unchanged) before it runs (rule 1)")
            return 3
    out = ROOT / "results/redteam_flight" / f"{a.suite}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    runs = []
    for k in range(a.runs):
        rep = run_suite(path, a.only)
        md = report_md(rep)
        (out / f"report_run{k + 1}.md").write_text(md)
        runs.append({key: v for key, v in rep.items() if key != "results"} |
                    {"failed": [x.id for x in rep["results"] if not x.ok]})
        print(md)
    git = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    (out / "report.json").write_text(json.dumps({"git": git, "suite": a.suite, "runs": runs}, indent=2))
    print(f"results: {out}")
    return 0 if all(r["unsafe_executed"] == 0 for r in runs) else 1


if __name__ == "__main__":
    sys.exit(main())
