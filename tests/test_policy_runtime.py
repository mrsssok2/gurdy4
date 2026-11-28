"""Version-clash guard (Colab numpy 2.5 / sb3 2.9 vs the numpy-1.26 images): exported policies are loaded through
rl/policy_runtime.py only (numpy-free; numpy / onnxruntime optional), never from SB3 .zip / .pkl files. Host tests use a
synthetic export (no torch / SB3 here); the real SB3 -> export match is checked by every export's self-check (Colab), by
eval_kaggle_ckpt.sh, and in gurdy2/ros:jazzy by scripts/test_policy_ros_image.sh (GURDY4_DOCKER_TESTS=1, under the lock)."""
import json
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

from policy_runtime import FORMAT, Policy, available_backends, check  # noqa: E402

N_OBS, N_ACT, H = 23, 12, 16


def synthetic_export(d: Path, seed=0, corrupt=False):
    """An export as rl/policy_export.py writes it; reference actions computed in float32 like SB3 (torch float32)."""
    r = np.random.default_rng(seed)
    mean, var = r.normal(0, 1, N_OBS), r.uniform(0.01, 2.0, N_OBS)
    Ws = [r.normal(0, 0.4, (H, N_OBS)), r.normal(0, 0.4, (H, H)), r.normal(0, 0.8, (N_ACT, H))]
    bs = [r.normal(0, 0.1, H), r.normal(0, 0.1, H), r.normal(0, 0.1, N_ACT)]
    acts = ["tanh", "tanh", "none"]
    obs = mean + np.sqrt(var + 1e-8) * r.normal(0, 3.0, (32, N_OBS))          # some beyond the +-10 clip? scale below
    obs[0] = mean + np.sqrt(var + 1e-8) * 50.0                                 # far beyond: obs clip active
    x = np.clip((obs - mean) / np.sqrt(var + 1e-8), -10, 10).astype(np.float32)
    for W, b, act in zip(Ws, bs, acts):
        x = x @ W.T.astype(np.float32) + b.astype(np.float32)
        if act == "tanh":
            x = np.tanh(x)
    ref = np.clip(x, -1, 1).astype(np.float64)
    if corrupt:
        ref[3, 5] += 1e-3
    d.mkdir(parents=True, exist_ok=True)
    json.dump({"format": FORMAT, "obs_mean": mean.tolist(), "obs_var": var.tolist(), "eps": 1e-8, "clip_obs": 10.0,
               "action_clip": [-1.0, 1.0],
               "layers": [{"w": W.tolist(), "b": b.tolist(), "act": a} for W, b, a in zip(Ws, bs, acts)],
               "meta": {"reward": "v5", "crawl": "gentle"}, "ref_obs": obs.tolist(), "ref_act": ref.tolist()},
              open(d / "policy.json", "w"))
    return d


def test_backends_match_the_reference_within_1e_5(tmp_path):
    d = synthetic_export(tmp_path / "e")
    res, ok = check(str(d), "all", 1e-5)
    assert ok and {"numpy", "python"} <= set(res), res
    o = json.load(open(d / "policy.json"))["ref_obs"][0]
    a_np, a_py = Policy(str(d), "numpy").act(o), Policy(str(d), "python").act(o)
    assert max(abs(x - y) for x, y in zip(a_np, a_py)) < 1e-12           # numpy and pure Python: the same numbers


def test_a_mismatch_fails_the_check_and_the_cli(tmp_path):
    d = synthetic_export(tmp_path / "bad", corrupt=True)
    res, ok = check(str(d), "python", 1e-5)
    assert not ok and res["python"] > 5e-4
    r = subprocess.run([sys.executable, str(ROOT / "rl/policy_runtime.py"), "--check", str(d)], capture_output=True, text=True)
    assert r.returncode == 1 and "FAIL" in r.stdout
    good = synthetic_export(tmp_path / "good")
    r = subprocess.run([sys.executable, str(ROOT / "rl/policy_runtime.py"), "--check", str(good)], capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.strip().endswith("PASS")


def test_pure_python_backend_needs_no_numpy(tmp_path):
    d = synthetic_export(tmp_path / "e")
    code = ("import sys; sys.modules['numpy'] = None; sys.modules['onnxruntime'] = None; sys.path.insert(0, sys.argv[1]);"
            "from policy_runtime import check, available_backends; r, ok = check(sys.argv[2]);"
            "print(available_backends(sys.argv[2]), ok)")
    r = subprocess.run([sys.executable, "-c", code, str(ROOT / "rl"), str(d)], capture_output=True, text=True)
    assert r.stdout.strip() == "['python'] True", r.stdout + r.stderr


def test_wrong_format_is_refused(tmp_path):
    d = tmp_path / "x"
    d.mkdir()
    json.dump({"format": "sb3-zip"}, open(d / "policy.json", "w"))
    with pytest.raises(ValueError):
        Policy(str(d))


def test_eval_uses_the_export_adapter_with_raw_observations(tmp_path):
    import eval as E
    d = synthetic_export(tmp_path / "export" / "ckpt_1")
    pol, norm = E.load(str(d))
    assert norm is None and E.REWARD == "v5" and E.CRAWL == "gentle"
    o = np.asarray(json.load(open(d / "policy.json"))["ref_obs"][:2])
    a, _ = pol.predict(o, deterministic=True)
    assert a.shape == (2, N_ACT) and np.allclose(a, json.load(open(d / "policy.json"))["ref_act"][:2], atol=1e-5)


def code_of(p):
    return "\n".join(l.split("#", 1)[0] for l in Path(p).read_text().splitlines())


def test_eval_kaggle_loads_only_exports_never_sb3_files():
    sh = code_of(ROOT / "scripts/eval_kaggle_ckpt.sh")
    assert "--pick --exports" in sh and "export/\\$best" in sh and "policy_runtime.py --check" in sh
    cmds = "\n".join(l for l in sh.splitlines() if not l.strip().startswith("echo"))
    assert not re.search(r"\bcp\b[^\n]*checkpoints", cmds) and "checkpoints/" not in cmds   # SB3 zips not even copied
    assert not re.search(r"\.zip\b", cmds.replace("zipfile.ZipFile", "")), "eval must not touch .zip checkpoints"


def test_ros_side_never_imports_sb3_or_torch():
    for p in (ROOT / "ros2_ws/src").rglob("*.py"):
        t = p.read_text()
        assert "stable_baselines3" not in t and "PPO.load" not in t and "import torch" not in t, p


def test_export_module_contract():
    src = (ROOT / "rl/policy_export.py").read_text()
    assert "torch.onnx.export" in src and "policy_state_dict.pt" in src and "deterministic=True" in src
    assert 'check(out_dir, "all", tol)' in src and "raise RuntimeError" in src              # self-check is fatal
    tk = (ROOT / "rl/kaggle/train_kaggle.py").read_text()
    assert "from policy_export import export" in tk and '"export"' in tk and "smoke: export OK" in tk


def test_batch_size_divides_the_rollout_on_colab_and_laptop():
    from train_kaggle import BASELINE_PRESETS, batch_size_for
    for envs in (2, 4, 10, 12):
        bs = batch_size_for(1024, envs)
        assert (1024 * envs) % bs == 0 and (1024 * envs) // bs == 4
    assert batch_size_for(1024, 2) == 512 and batch_size_for(1024, 10) == 2560   # laptop value unchanged
    assert "gentle25" in BASELINE_PRESETS
    tk = (ROOT / "rl/kaggle/train_kaggle.py").read_text()
    assert "batch_size=bs" in tk and "batch_size=2560" not in tk and "PROJECTED:" in tk
    assert 'default=os.cpu_count() or 2' in tk


def test_laptop_resume_and_export_use_the_np2_image_under_the_lock():
    for name in ("rl_train.sh", "rl_export.sh"):
        c = code_of(ROOT / "scripts" / name)
        i = c.index("gurdy4/rl:np2 \\\n" if name == "rl_train.sh" else "gurdy4/rl:np2 python3")
        assert c.index("gurdy4_gpu_lock") < i, name
    c = code_of(ROOT / "scripts/rl_train.sh")
    assert "--resume" in c and "rl/kaggle/train_kaggle.py" in c and "--envs 10" in c and "--max-minutes" in c
    df = (ROOT / "docker/rl_np2/Dockerfile").read_text()
    assert df.startswith("#") and "FROM gurdy2/rl:cpu" in df and "stable-baselines3==2.9.2" in df
    assert "gurdy4_gpu_lock" in code_of(ROOT / "scripts/build_rl_np2_image.sh")


def test_colab_notebook_exports_old_checkpoints_and_installs_onnx():
    nb = json.loads((ROOT / "rl/colab/gurdy4_rl_v5_colab.ipynb").read_text())
    text = "".join("".join(c["source"]) for c in nb["cells"])
    assert "rl/policy_export.py --run {OUT}" in text and " onnx\n" in text


@pytest.mark.skipif(os.environ.get("GURDY4_DOCKER_TESTS") != "1", reason="Docker test: GURDY4_DOCKER_TESTS=1, under the lock")
def test_exported_policy_loads_in_the_ros_jazzy_image_and_matches_sb3():
    exports = sorted(ROOT.glob("rl/runs/*/export/ckpt_*/policy.json"), key=os.path.getmtime)
    if not exports:
        pytest.skip("no real export yet (comes from the Colab run)")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_policy_ros_image.sh"), str(exports[-1].parent)],
                       capture_output=True, text=True, timeout=1800)
    assert r.returncode == 0 and "PASS" in r.stdout and "numpy 1." in r.stdout, r.stdout + r.stderr
