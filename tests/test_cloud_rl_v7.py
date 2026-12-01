"""RL gait v7 on a rented Vast CPU box (scripts/cloud_run_rl_v7.sh): cost projection + shared-cap refusal, the DEV verdict
against the scripted gentle25 crawl, the upload bundle, and the whole script flow (stops, resume, tarball) on STUB
trainer / eval files (no MuJoCo on the host). NOT a real training run."""
import csv
import json
import os
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))
import cloud_cost  # noqa: E402
import v7_verdict  # noqa: E402

SCRIPT = ROOT / "scripts/cloud_run_rl_v7.sh"


# ------------------------------------------------------------------ cost
def _progress(path, sps_rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["minutes", "steps", "sps", "ep_rew_mean", "ep_len_mean_s", "penalty_scale", "terms_per_step"])
        for k, s in enumerate(sps_rows):
            w.writerow([k, (k + 1) * 10000, s, 0, 0, 0, "{}"])


def test_measured_speed_skips_the_warm_up(tmp_path):
    _progress(tmp_path / "progress.csv", [500, 900, 4000, 4100, 3900, 4000, 4050, 3950])
    assert cloud_cost.measured_sps(tmp_path / "progress.csv") == pytest.approx(4000, abs=60)
    _progress(tmp_path / "p2.csv", [4000, 4000])
    with pytest.raises(ValueError):
        cloud_cost.measured_sps(tmp_path / "p2.csv")                 # too few rows: no projection


def test_projection_and_the_shared_cap():
    p = cloud_cost.project(sps=4000, target=60e6, price=0.30, currency="USD", usd_inr=93, cap_inr=1000, spent_inr=0,
                           ckpt_min=30)
    assert p["train_h"] == pytest.approx(60e6 / 4000 / 3600)
    assert p["n_ckpt"] == 10 and p["eval_h"] > 0 and p["total_h"] > p["train_h"]
    assert p["inr"] == pytest.approx(p["total_h"] * 0.30 * 93) and not p["over"]
    q = cloud_cost.project(sps=4000, target=60e6, price=0.30, currency="USD", usd_inr=93, cap_inr=1000, spent_inr=900,
                           ckpt_min=30)
    assert q["over"] and "OVER THE SHARED CAP" in q["text"]
    r = cloud_cost.project(sps=4000, target=60e6, price=25, currency="INR", usd_inr=93, cap_inr=1000, spent_inr=0,
                           ckpt_min=30)
    assert r["inr"] == pytest.approx(r["total_h"] * 25)


def test_cost_cli_exit_codes(tmp_path):
    _progress(tmp_path / "progress.csv", [4000] * 8)
    base = [sys.executable, str(ROOT / "rl/cloud_cost.py"), str(tmp_path), "--price-per-h", "0.3", "--currency", "USD",
            "--target", "60e6", "--ckpt-min", "30"]
    assert subprocess.run(base, capture_output=True).returncode == 0
    assert subprocess.run(base + ["--spent-inr", "990"], capture_output=True).returncode == 1


# ------------------------------------------------------------------ DEV verdict
def test_verdict_must_beat_gentle25():
    base = {"mean_norm_err": 0.797, "falls_per_min_sum": 0.0}
    assert v7_verdict.verdict({"mean_norm_err": 0.70, "falls_per_min_sum": 0.0}, base)["verdict"] == "PASS"
    assert v7_verdict.verdict({"mean_norm_err": 0.885, "falls_per_min_sum": 0.0}, base)["verdict"] == "FAIL"   # v6 dev1
    assert v7_verdict.verdict({"mean_norm_err": 0.70, "falls_per_min_sum": 0.5}, base)["verdict"] == "FAIL"    # falls more


# ------------------------------------------------------------------ bundle
def test_bundle_has_what_the_box_needs_and_no_secrets(tmp_path):
    r = subprocess.run(["bash", str(ROOT / "scripts/make_rl_v7_bundle.sh"), str(tmp_path / "b.tar.gz")], cwd=ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    names = set(tarfile.open(tmp_path / "b.tar.gz").getnames())
    for need in ("rl/walk_env.py", "rl/crawl.py", "rl/reward_v5.py", "rl/reward_v6.py", "rl/eval.py", "rl/policy_export.py",
                 "rl/policy_runtime.py", "rl/cloud_cost.py", "rl/v7_verdict.py", "rl/model/gurdy4.xml",
                 "rl/kaggle/train_kaggle.py", "scripts/cloud_run_rl_v7.sh", "REPO_COMMIT"):
        assert need in names, need
    assert not any(n.startswith(("rl/runs", "docs", "ros2_ws")) for n in names)


# ------------------------------------------------------------------ the script flow on stubs
STUB_TRAIN = r'''
import argparse, csv, json, os, sys
ap = argparse.ArgumentParser()
for k in ("--out", "--reward", "--crawl", "--envs", "--ckpt-min", "--max-minutes", "--print-min", "--total-steps", "--seed"):
    ap.add_argument(k)
ap.add_argument("--smoke", action="store_true")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
open(os.path.join(os.environ["STUB_LOG"]), "a").write(" ".join(sys.argv[1:]) + "\n")
if a.smoke:
    print("smoke: OK (train + resume + export)"); sys.exit(0)
st = os.path.join(a.out, "state.json")
done = json.load(open(st))["num_timesteps"] if os.path.exists(st) else 0
total = int(float(a.total_steps))
if os.environ.get("STUB_CRASH_ONCE") and not os.path.exists(st) and not a.max_minutes:
    json.dump({"num_timesteps": total // 2}, open(st, "w")); sys.exit(1)       # a disconnect mid-run
with open(os.path.join(a.out, "progress.csv"), "a", newline="") as f:
    w = csv.writer(f)
    if done == 0:
        w.writerow(["minutes", "steps", "sps", "ep_rew_mean", "ep_len_mean_s", "penalty_scale", "terms_per_step"])
    for k in range(8):
        w.writerow([k, done + k, 4000, 0, 0, 0, "{}"])
n = total if not a.max_minutes else 100000
os.makedirs(os.path.join(a.out, "export", f"ckpt_final_{n}"), exist_ok=True)
open(os.path.join(a.out, "export", f"ckpt_final_{n}", "policy.json"), "w").write("{}")
json.dump({"num_timesteps": n}, open(st, "w"))
'''
STUB_EVAL = r'''
import json, os, sys
SCENARIOS = [("forward", (0.1, 0.0, 0.0), 30.0)]
REWARD, CRAWL = "v1", "v1"
def run(model, nrm, cmd, sec, frames=None, seed=0):
    return {"v_err_cycle_mps": 0.08, "wz_err_cycle_rps": 0.0, "falls_per_min": 0.0}
if __name__ == "__main__":
    run_name = sys.argv[sys.argv.index("--run") + 1]
    rd = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", run_name)
    json.dump({"pick": [{"ckpt": "ckpt_final", "score": -0.5, "mean_norm_err": float(os.environ.get("STUB_ERR", "0.5")),
                         "falls_per_min_sum": 0.0}], "ckpt": "ckpt_final", "scenarios": {}},
              open(os.path.join(rd, "eval.json"), "w"))
    print("best: ckpt_final")
'''


def _fake_work(tmp_path):
    work = tmp_path / "work"
    (work / "rl/kaggle").mkdir(parents=True)
    (work / "scripts").mkdir()
    (work / "rl/kaggle/train_kaggle.py").write_text(STUB_TRAIN)
    (work / "rl/eval.py").write_text(STUB_EVAL)
    for f in ("cloud_cost.py", "v7_verdict.py"):
        shutil.copy(ROOT / "rl" / f, work / "rl" / f)
    shutil.copy(SCRIPT, work / "scripts/cloud_run_rl_v7.sh")
    (work / "REPO_COMMIT").write_text("test\n")
    return work


def _run(tmp_path, work, answers, *extra, env_extra=None):
    env = {**os.environ, "BASE": str(tmp_path / "base"), "PY": sys.executable, "STUB_LOG": str(tmp_path / "calls.log"),
           **(env_extra or {})}
    return subprocess.run(["bash", str(work / "scripts/cloud_run_rl_v7.sh"), "--price-per-h", "0.3", "--currency", "USD",
                           "--name", "v7t", "--cpu-dry-run", *extra], input=answers, capture_output=True, text=True,
                          env=env)


def test_stop_1_says_no(tmp_path):
    work = _fake_work(tmp_path)
    r = _run(tmp_path, work, "n\n")
    assert r.returncode == 0 and "DESTROY" in r.stdout and "smoke: OK" in r.stdout
    assert "--max-minutes" not in (tmp_path / "calls.log").read_text()     # no speed test, no full run


def test_stop_2_says_no_and_a_rerun_skips_done_stages(tmp_path):
    work = _fake_work(tmp_path)
    r = _run(tmp_path, work, "y\nn\n")
    assert r.returncode == 0 and "PROJECTED cost" in r.stdout and "full run not started" in r.stdout
    calls = (tmp_path / "calls.log").read_text().splitlines()
    assert len(calls) == 2                                                  # smoke + speed test
    r = _run(tmp_path, work, "n\n")                                         # re-run: smoke + speed test are done
    assert r.returncode == 0 and len((tmp_path / "calls.log").read_text().splitlines()) == 2


def test_over_the_cap_never_asks_to_start(tmp_path):
    work = _fake_work(tmp_path)
    r = _run(tmp_path, work, "y\ny\n", "--spent-inr", "999.99")
    assert r.returncode == 1 and "OVER THE SHARED CAP" in r.stdout and "Start the full run" not in r.stdout


def test_full_run_resumes_then_dev_eval_and_tarball(tmp_path):
    work = _fake_work(tmp_path)
    r = _run(tmp_path, work, "y\ny\n", env_extra={"STUB_CRASH_ONCE": "1"})
    assert r.returncode == 1 and "re-run this script to resume" in r.stdout
    r = _run(tmp_path, work, "y\n", env_extra={"STUB_ERR": "0.5"})          # resumes; stop 2 asked again (no full/ start)
    assert r.returncode == 0, r.stdout + r.stderr
    v = json.loads((work / "rl/runs/v7t/verdict.json").read_text())
    assert v["verdict"] == "PASS" and v["set"] == "DEV" and "DEV only" in r.stdout
    tb = tmp_path / "base/runs/gurdy4_rl_v7t.tar.gz"
    assert tb.exists() and "sha256" in r.stdout
    names = tarfile.open(tb).getnames()
    assert any(n.endswith("v7t/verdict.json") for n in names) and any(n.endswith("v7t_cloud/speedtest/cost.txt") for n in names)
    assert "DESTROY" in r.stdout


def test_needs_a_price(tmp_path):
    work = _fake_work(tmp_path)
    r = subprocess.run(["bash", str(work / "scripts/cloud_run_rl_v7.sh"), "--cpu-dry-run"], capture_output=True, text=True,
                       env={**os.environ, "BASE": str(tmp_path / "base"), "PY": sys.executable})
    assert r.returncode == 2 and "--price-per-h" in r.stdout
