#!/usr/bin/env python3
"""Read a Colab (numpy 2 / sb3 2.9) PPO checkpoint in an image with OTHER versions (gurdy2/rl:cpu: numpy 1.26, sb3
2.4.1, torch 2.5.1) without unpickling foreign objects, and export it (rl/policy_export.py format).

Why: the SB3 .zip "data" entry and the VecNormalize .pkl contain numpy-2 / gymnasium-1.4 pickles. Only three things are
needed and none of them requires those pickles:
  * the policy weights: policy.pth inside the zip is a plain torch state_dict -> torch.load(weights_only=True);
  * the architecture: "policy_kwargs" in the zip's data JSON is plain JSON (net_arch, log_std_init);
  * the observation statistics: VecNormalize.obs_rms (mean, var), clip_obs, epsilon -> read with a RESTRICTED unpickler
    that maps numpy 2's `numpy._core` to this numpy's `numpy.core`, rebuilds only numpy arrays / dtypes / scalars, and
    replaces every other class (VecNormalize, RunningMeanStd, gymnasium spaces, RNGs) by an inert stub that only stores
    its state. Nothing from the file is executed.
The SB3 policy is then REBUILT in this image's sb3 (same class, same net_arch, strict state_dict load) and its
predict(deterministic=True) gives the reference actions the export is checked against (1e-5). Caveat, recorded in the
export's meta: that reference is this sb3 version's forward pass on the identical weights, not sb3 2.9 itself.

    python3 rl/portable_ckpt.py --run DIR           # every checkpoints/ckpt_*.zip -> DIR/export/ckpt_*/
"""
from __future__ import annotations

import glob
import io
import json
import os
import pickle
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

class _Stub:
    """Inert stand-in for any non-numpy class in the pickle: stores constructor args and state, runs nothing."""

    def __init__(self, *args, **kwargs):
        self._args = args

    def __call__(self, *args, **kwargs):          # a stubbed callable stays inert when the pickle calls it
        return _Stub(*args)

    def __setstate__(self, state):
        if isinstance(state, tuple) and len(state) == 2 and isinstance(state[1], dict):
            state = {**(state[0] or {}), **state[1]}
        if isinstance(state, dict):
            self.__dict__.update(state)
        else:
            self._state = state


def _stub_class(module, name):
    return type(f"Stub[{module}.{name}]", (_Stub,), {})


class _RestrictedUnpickler(pickle.Unpickler):
    """numpy arrays / dtypes / scalars (from numpy 1 or 2 pickles) are rebuilt; every other class becomes a stub."""

    def find_class(self, module, name):
        import numpy
        if module in ("numpy._core.multiarray", "numpy.core.multiarray") and name in ("_reconstruct", "scalar"):
            mod = getattr(numpy, "_core", None) if hasattr(numpy, "_core") else None
            mod = getattr(mod, "multiarray", None) if mod is not None else None
            return getattr(mod or numpy.core.multiarray, name)
        if module in ("numpy._core.numeric", "numpy.core.numeric") and name == "_frombuffer":   # protocol-5 arrays
            core = numpy._core if hasattr(numpy, "_core") else numpy.core
            return core.numeric._frombuffer
        if module == "numpy" and name in ("ndarray", "dtype"):
            return getattr(numpy, name)
        if module == "copyreg" and name in ("_reconstructor", "__newobj__"):
            import copyreg
            return getattr(copyreg, name)
        if module == "builtins" and name in ("object", "dict", "list", "tuple", "set", "frozenset", "float", "int", "bool",
                                             "complex", "slice", "bytearray"):
            import builtins
            return getattr(builtins, name)
        if module == "collections" and name == "OrderedDict":
            import collections
            return collections.OrderedDict
        return _stub_class(module, name)


def read_obs_norm(vecnorm_pkl):
    """(mean, var, clip_obs, epsilon) from a VecNormalize pickle of any numpy / sb3 version, without running its code."""
    import numpy as np
    with open(vecnorm_pkl, "rb") as f:
        vn = _RestrictedUnpickler(f).load()
    rms = vn.__dict__["obs_rms"].__dict__
    mean, var = np.asarray(rms["mean"], dtype=np.float64), np.asarray(rms["var"], dtype=np.float64)
    assert mean.ndim == 1 and mean.shape == var.shape and np.all(np.isfinite(mean)) and np.all(var >= 0)
    return mean, var, float(vn.__dict__["clip_obs"]), float(vn.__dict__["epsilon"])


def rebuild_ppo(ckpt_zip, env):
    """An SB3 PPO with the checkpoint's architecture and weights, built by THIS sb3 (strict state_dict load)."""
    import torch
    from stable_baselines3 import PPO
    z = zipfile.ZipFile(ckpt_zip)
    data = json.loads(z.read("data"))
    pk = {k: v for k, v in data["policy_kwargs"].items() if not k.startswith(":")}
    sd = torch.load(io.BytesIO(z.read("policy.pth")), map_location="cpu", weights_only=True)
    model = PPO("MlpPolicy", env, policy_kwargs=pk, device="cpu", n_steps=64, batch_size=64)
    model.policy.load_state_dict(sd, strict=True)                  # raises on any missing / unexpected / mis-shaped tensor
    model.num_timesteps = int(data.get("num_timesteps", 0))
    return model, data, z.read("_stable_baselines3_version").decode().strip()


def export_portable(ckpt_zip, out_dir, reward, crawl, tol=1e-5):
    from policy_export import export
    from walk_env import WalkEnv
    vn = os.path.join(os.path.dirname(ckpt_zip), os.path.basename(ckpt_zip).replace("ckpt_", "vecnorm_").replace(".zip", ".pkl"))
    mean, var, clip_obs, eps = read_obs_norm(vn)
    env = WalkEnv(reward=reward, crawl=crawl)
    model, data, src_ver = rebuild_ppo(ckpt_zip, env)
    assert mean.size == env.observation_space.shape[0], (mean.size, env.observation_space.shape)

    class RMS:
        pass
    rms = RMS()
    rms.mean, rms.var = mean, var
    import stable_baselines3
    meta = {"reward": reward, "crawl": crawl, "num_timesteps": model.num_timesteps, "source": os.path.basename(ckpt_zip),
            "trained_with_sb3": src_ver, "reference": f"sb3 {stable_baselines3.__version__} rebuilt policy, identical weights "
            "(portable_ckpt.py; not the training sb3 itself)"}
    return export(model, rms, clip_obs, eps, out_dir, meta, tol=tol)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True)
    a = ap.parse_args(argv)
    cfg = json.load(open(os.path.join(a.run, "config.json")))
    for ck in sorted(glob.glob(os.path.join(a.run, "checkpoints", "ckpt_*.zip"))):
        name = os.path.splitext(os.path.basename(ck))[0]
        out = os.path.join(a.run, "export", name)
        if os.path.exists(os.path.join(out, "policy.json")):
            continue
        res = export_portable(ck, out, cfg.get("reward", "v5"), cfg.get("crawl", "v1"))
        print(f"{name}: exported, max |a - a_sb3| {res}", flush=True)


if __name__ == "__main__":
    main()
