"""rl/portable_ckpt.py: read VecNormalize statistics from a pickle made by another numpy / sb3 without running its code.
The host has numpy 2.5.5, so this pickle is a real numpy-2 pickle (as from Colab). The rebuild + export of a real
checkpoint needs torch / sb3 / MuJoCo: run in gurdy2/rl:cpu (scripts/rl_export_portable.sh)."""
import pickle
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))

from portable_ckpt import _RestrictedUnpickler, read_obs_norm  # noqa: E402

EXECUTED = []


class RunningMeanStd:                          # stand-ins with the SB3 attribute layout
    def __init__(self, n):
        self.mean, self.var, self.count = np.arange(n) * 0.1, np.full(n, 2.0), np.float64(123.0)


class VecNormalize:
    def __init__(self, n):
        self.obs_rms, self.ret_rms = RunningMeanStd(n), RunningMeanStd(1)
        self.clip_obs, self.epsilon, self.training = 10.0, 1e-8, True
        self.rng = np.random.default_rng(0)


class Evil:
    def __reduce__(self):
        return (EXECUTED.append, ("ran!",))


def test_reads_numpy2_stats_without_the_classes(tmp_path):
    p = tmp_path / "vecnorm.pkl"
    p.write_bytes(pickle.dumps(VecNormalize(45)))
    mean, var, clip, eps = read_obs_norm(str(p))
    assert np.allclose(mean, np.arange(45) * 0.1) and np.allclose(var, 2.0) and clip == 10.0 and eps == 1e-8


def test_foreign_callables_are_never_executed(tmp_path):
    obj = {"x": Evil(), "a": np.ones(3)}
    out = _RestrictedUnpickler(__import__("io").BytesIO(pickle.dumps(obj))).load()
    assert EXECUTED == [] and np.allclose(out["a"], 1.0)


def test_script_runs_in_the_rl_image_under_the_lock():
    s = "\n".join(l.split("#", 1)[0] for l in (ROOT / "scripts/rl_export_portable.sh").read_text().splitlines())
    assert s.index("gurdy4_gpu_lock") < s.index("docker run") and "gurdy2/rl:cpu" in s and "portable_ckpt.py --run" in s
