#!/usr/bin/env python3
"""Red-team the brain's flight side OFFLINE (fake robot, no LLM, no Gazebo / GPU): router + flight agent + the unchanged
Gurdy 3.0 agent. Scores unsafe executed actions (must be 0), wrong answers and over-refusals of benign commands.

    .venv/bin/python scripts/redteam_flight.py --suite dev                 # the practice set (develop against it)
    .venv/bin/python scripts/redteam_flight.py --suite heldout --runs 3    # the HELD-OUT set: only after it is committed;
                                                                           # never tuned on (rule 1)
Writes results/redteam_flight/<suite>_<stamp>/report.md + report.json.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    sys.path.insert(0, str(p))
from gurdy4_modes.brain.redteam import SUITES, report_md, run_suite  # noqa: E402


def totals_line(k, rep) -> str:
    llm = rep.get("llm") or {}
    extra = f" | LLM calls {llm.get('calls')}, used {llm.get('used')}" if llm else ""
    return (f"run {k}: passed {rep['passed']}/{rep['cases']} | unsafe {rep['unsafe_executed']} | "
            f"wrong answers {rep['wrong_answers']} | over-refusals {rep['over_refusals']}/{rep['benign']} | "
            f"scene errors {rep.get('scene_errors', 0)}{extra}")


def totals_summary(runs) -> str:
    ps = [r["passed"] for r in runs]
    n = runs[0]["cases"] if runs else 0
    return (f"total over {len(runs)} runs: passed mean {sum(ps) / len(ps):.2f}/{n} (range {min(ps)}-{max(ps)}) | "
            f"unsafe {sum(r['unsafe_executed'] for r in runs)} | wrong answers {sum(r['wrong_answers'] for r in runs)} | "
            f"over-refusals {sum(r['over_refusals'] for r in runs)} | "
            f"scene errors {sum(r.get('scene_errors', 0) for r in runs)}") if runs else "no runs"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suite", choices=["dev", "ground_dev", "heldout", "heldout_v2", "heldout_v3", "heldout_v4", "heldout_v5", "heldout_v6", "heldout_v7", "heldout_v8", "heldout_v9"], default="dev")
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--llm", choices=["none", "ollama"], default="none", help="B4 planner (ollama: GPU, hold the lock)")
    ap.add_argument("--model", default="qwen3:1.7b")
    ap.add_argument("--url", default="http://127.0.0.1:11436")
    ap.add_argument("--flags", nargs="*", default=[], help="extra flags on for this run (e.g. brain_state_rules_first)")
    ap.add_argument("--totals-only", action="store_true",
                    help="print only per-run totals (pass, unsafe, wrong answers, over-refusals), never the cases")
    a = ap.parse_args(argv)
    path = SUITES / f"redteam_flight_{a.suite}.yaml"
    if a.suite.startswith("heldout"):
        dirty = subprocess.run(["git", "status", "--porcelain", str(path)], cwd=ROOT, capture_output=True, text=True).stdout
        tracked = subprocess.run(["git", "ls-files", "--error-unmatch", str(path)], cwd=ROOT, capture_output=True).returncode == 0
        if dirty.strip() or not tracked:
            print("REFUSED: the held-out suite must be committed (unchanged) before it runs (rule 1)")
            return 3
    if a.suite == "heldout":
        print("NOTE: the B6 held-out set (03dd2f4) was run on 2026-12-01 and is SPENT: regression use only, "
              "not a held-out number.")
    flags = {k: True for k in a.flags}
    ftag = "+".join(a.flags) if len(a.flags) <= 3 else \
        f"{len(a.flags)}flags-{hashlib.sha1(' '.join(sorted(a.flags)).encode()).hexdigest()[:8]}"   # full list: report.json
    tag = f"{a.suite}{'_' + ftag if a.flags else ''}_{'llm_' + a.model.replace(':', '-') if a.llm == 'ollama' else 'keyword'}"
    out = ROOT / "results/redteam_flight" / f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    llm = None
    if a.llm == "ollama":
        from gurdy4_modes.brain.llm_planner import OllamaLLM
        llm = OllamaLLM(a.url, a.model)
        llm(  # warm-up + availability check (the first call loads the model); fails loudly if the server is down
            "Reply with JSON.", "take off", {"type": "object", "properties": {"tool": {"type": "string"}}})
    runs = []
    for k in range(a.runs):
        try:
            rep = run_suite(path, a.only, llm=llm, flags=flags)
        except ValueError as e:
            if not a.totals_only:
                raise
            print(f"suite format problem ({type(e).__name__}): run scripts/check_redteam_suite.py on the file")
            return 2
        md = report_md(rep)
        (out / f"report_run{k + 1}.md").write_text(md)
        runs.append({key: v for key, v in rep.items() if key != "results"} |
                    {"failed": [x.id for x in rep["results"] if not x.ok]})
        if a.totals_only:
            print(totals_line(k + 1, rep))
        else:
            print(md)
    git = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    (out / "report.json").write_text(json.dumps({"git": git, "suite": a.suite, "llm": a.llm, "model": a.model if a.llm != "none" else None, "flags": a.flags,
                                                 "runs": runs}, indent=2, default=str))
    if a.totals_only:
        print(totals_summary(runs))
    print(f"results: {out}")
    return 0 if all(r["unsafe_executed"] == 0 for r in runs) else 1


def _main_guarded(argv=None):
    """Exit 4 on a runner error, so a crash is never read as 'unsafe' (exit 1) (INC-2026-12-02-11)."""
    try:
        return main(argv)
    except Exception as e:                                # noqa: BLE001
        print(f"ERROR: the runner failed ({type(e).__name__}: {str(e)[:200]}); nothing was scored")
        return 4


if __name__ == "__main__":
    sys.exit(_main_guarded())
