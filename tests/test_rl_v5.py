"""RL v5 prep (no MuJoCo on the host): the per-gait-cycle reward pieces, the Kaggle script's resume logic, the notebook,
the upload bundle (contents + secrets scan) and the wiring into walk_env / eval."""
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))
sys.path.insert(0, str(ROOT / "rl/kaggle"))

from reward_v5 import CycleAverage, tracking_terms  # noqa: E402

DT = 0.02
PINS = ("numpy==2.5.5", "mujoco==3.3.0", "gymnasium==1.4.0", "stable-baselines3==2.9.2")   # worked on Colab (Py 3.13)


def surge(t, mean=0.10, amp=0.3, period=1.2):
    return mean + amp * math.sin(2 * math.pi * t / period)


def test_cycle_average_is_the_mean_of_the_last_cycle():
    c = CycleAverage(4)
    for v in (1, 2, 3, 4, 5, 6):
        m = c.push([v, 0, 0])
    assert c.full and m[0] == pytest.approx((3 + 4 + 5 + 6) / 4)
    c.reset()
    assert c.mean()[0] == 0.0 and not c.full


def test_cycle_tracking_ignores_the_stride_surge_that_broke_v4():
    """A crawl at exactly the commanded MEAN speed with a +-0.3 m/s surge inside each 1.2 s cycle: v5 (cycle average)
    gives full tracking credit; v4 (0.2 s EMA, same kernel) gave almost none most of the time."""
    n = round(1.2 / DT)
    c = CycleAverage(n)
    ema, v4 = 0.0, []
    for k in range(3 * n):
        v = surge(k * DT)
        m = c.push([v, 0.0, 0.0])
        ema += (v - ema) * min(1.0, DT / 0.2)
        v4.append(math.exp(-(ema - 0.10) ** 2 / 0.001))
    lin, yaw, still = tracking_terms(m, (0.10, 0.0, 0.0))
    assert lin > 0.99 and yaw > 0.99 and still == 0.0
    assert np.mean(v4[-n:]) < 0.5


def test_standing_under_a_move_command_earns_nothing_and_is_penalised():
    lin, yaw, still = tracking_terms([0.0, 0.0, 0.0], (0.10, 0.0, 0.0))
    assert lin < 1e-4 and still == 1.0
    lin, yaw, still = tracking_terms([0.0, 0.0, 0.0], (0.0, 0.0, 0.0))
    assert lin == 1.0 and yaw == 1.0 and still == 0.0


def test_resume_source(tmp_path):
    from train_kaggle import resume_source
    out = tmp_path / "out"
    assert resume_source(str(out)) is None
    prev = tmp_path / "input/prev_version/gurdy4_v5"
    (prev / "checkpoints").mkdir(parents=True)
    for f in ("checkpoints/latest.zip", "checkpoints/vecnorm_latest.pkl", "progress.csv", "state.json", "config.json"):
        (prev / f).write_text("x")
    src = resume_source(str(out), str(tmp_path / "input"))
    assert src == str(out / "checkpoints/latest.zip") and (out / "progress.csv").exists()
    assert resume_source(str(out)) == src                     # the second session finds its own latest first


def test_train_script_parses_without_heavy_imports():
    r = subprocess.run([sys.executable, str(ROOT / "rl/kaggle/train_kaggle.py"), "--help"], capture_output=True, text=True)
    assert r.returncode == 0 and "--total-steps" in r.stdout and "--resume" in r.stdout and "--baselines" in r.stdout
    src = (ROOT / "rl/kaggle/train_kaggle.py").read_text()
    assert "signal.SIGTERM" in src and "reset_num_timesteps=False" in src and 'latest.zip' in src


def test_notebook_is_valid_and_pins_the_versions():
    nb = json.loads((ROOT / "rl/kaggle/gurdy4_rl_v5.ipynb").read_text())
    text = "".join("".join(c["source"]) for c in nb["cells"])
    assert nb["nbformat"] == 4
    for pin in PINS:
        assert pin in text
    assert "--smoke" in text and "--baselines" in text and "--crawl gentle" in text and "--resume" in text


def test_bundle_contents_and_no_personal_data():
    r = subprocess.run(["bash", str(ROOT / "scripts/make_kaggle_bundle.sh")], capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr
    import zipfile
    names = set(zipfile.ZipFile(ROOT / "dist/gurdy4_rl_v5.zip").namelist())
    assert names == {f"gurdy4_rl_v5/rl/{f}" for f in ("walk_env.py", "crawl.py", "reward_v5.py", "eval.py",
                                                     "policy_export.py", "policy_runtime.py",
                                                     "model/gurdy4.xml", "kaggle/train_kaggle.py", "kaggle/README.md")}
    assert not any(n.endswith((".zip", ".pkl", ".env")) for n in names)


def test_secrets_scan_rejects_a_planted_key_and_email(tmp_path):
    s = (ROOT / "scripts/make_kaggle_bundle.sh").read_text()
    pat = re.search(r'grep -rInEi "(.*)" "\$B"', s).group(1).replace('\\"', '"')
    clean = tmp_path / "clean"
    bad = tmp_path / "bad"
    clean.mkdir()
    bad.mkdir()
    (clean / "doc.md").write_text("no secrets, no keys, no token in this upload\n")
    (bad / "a.py").write_text('API_KEY = "sk-1234567890abcdef"\n')
    (bad / "b.md").write_text("contact someone@example.com\n")
    run = lambda d: subprocess.run(["grep", "-rInEi", pat, str(d)], capture_output=True, text=True).returncode  # noqa: E731
    assert run(clean) == 1 and run(bad) == 0


def test_env_and_eval_wiring_for_v5_and_the_crawl_preset():
    env = (ROOT / "rl/walk_env.py").read_text()
    assert 'crawl="v1"' in env and "Crawl(self.m, preset=crawl)" in env and "CycleAverage" in env
    assert "gait_period = self.crawl.t_cycle" in env
    ev = (ROOT / "rl/eval.py").read_text()
    assert 'c.get("crawl", "v1")' in ev and "--crawl" in ev
    sh = (ROOT / "scripts/eval_kaggle_ckpt.sh").read_text()
    assert "gurdy4_gpu_lock" in sh and "--scripted --crawl" in sh and "compare_runs.py" in sh


def test_colab_notebook_drive_resume_and_session_budget():
    nb = json.loads((ROOT / "rl/colab/gurdy4_rl_v5_colab.ipynb").read_text())
    assert nb["nbformat"] == 4
    code = [c for c in nb["cells"] if c["cell_type"] == "code"]
    text = "".join("".join(c["source"]) for c in code)
    for need in ("drive.mount('/content/drive')", "/content/drive/MyDrive/gurdy4", "gurdy4_rl_v5.zip", "runs/v5",
                 *PINS, "os.kill(os.getpid(), 9)", "--smoke", "--baselines",
                 "--ckpt-min 15", "--max-minutes {MAXMIN}", "--out {OUT}", "--crawl gentle"):
        assert need in text, need
    budget = int(re.search(r"SESSION_BUDGET_MIN = (\d+)", text).group(1))
    assert budget < 240                                         # the whole session stays under ~4 h
    for c in code:                                              # every cell compiles once the IPython lines are removed
        py = "\n".join(l for l in "".join(c["source"]).splitlines() if not l.lstrip().startswith(("!", "%")))
        compile(py, "cell", "exec")
    tk = (ROOT / "rl/kaggle/train_kaggle.py").read_text()
    assert "--max-minutes" in tk and "--print-min" in tk
    assert "all measured" in tk and 'f"stopped_{model.num_timesteps}"' in tk
    readme = (ROOT / "rl/colab/README.md").read_text()
    assert "Run all" in readme and "eval_kaggle_ckpt.sh" in readme and "My Drive/gurdy4/gurdy4_rl_v5.zip" in readme


def test_no_old_pins_and_bundle_code_is_numpy2_clean():
    for nbp in ("rl/colab/gurdy4_rl_v5_colab.ipynb", "rl/kaggle/gurdy4_rl_v5.ipynb"):
        t = (ROOT / nbp).read_text()
        assert "gymnasium==1.0.0" not in t and "stable-baselines3==2.4.1" not in t, nbp
    removed = re.compile(r"np\.(float_|complex_|bool8|int0|uint0|object0|str0|product|cumproduct|alltrue|sometrue|NaN|NINF|"
                         r"PINF|infty|Inf\b|asfarray|round_|in1d|trapz|row_stack|string_|unicode_|msort)\b|\.tostring\(\)")
    for f in ("walk_env.py", "crawl.py", "reward_v5.py", "eval.py", "policy_export.py", "policy_runtime.py",
              "kaggle/train_kaggle.py"):
        hits = [l for l in (ROOT / "rl" / f).read_text().splitlines() if removed.search(l)]
        assert not hits, (f, hits)
    import numpy
    assert numpy.__version__.startswith("2.")                 # the host tests (crawl, reward_v5) run on numpy 2
