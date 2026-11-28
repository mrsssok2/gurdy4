#!/usr/bin/env python3
"""Export a trained SB3 PPO walking policy (+ its VecNormalize observation statistics) to a numpy-version-free form that
rl/policy_runtime.py loads: policy.json (plain floats + SB3 reference actions), policy.onnx and policy_state_dict.pt.

Runs where the checkpoint was made (same numpy / sb3: Colab, or the laptop's gurdy4/rl:np2 image): SB3 .zip / .pkl
files hold numpy pickles that do not load across numpy 1 <-> 2. After the export nothing else needs SB3.

The exported function is SB3's deterministic action: clip((obs - mean) / sqrt(var + eps), +-clip_obs) -> actor MLP
(tanh hidden layers) -> action_net -> clip to the action bounds. Every export checks itself: the runtime's numpy and
pure-Python backends (and onnxruntime when installed) must match SB3's predict within 1e-5, else it raises.

    python3 rl/policy_export.py --ckpt RUN/checkpoints/ckpt_X.zip [--out DIR]     # vecnorm_X.pkl next to it
    python3 rl/policy_export.py --run RUN                                         # every ckpt_*.zip -> RUN/export/<name>/
"""
from __future__ import annotations

import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def _actor_layers(policy):
    import torch.nn as nn
    from stable_baselines3.common.torch_layers import FlattenExtractor
    assert isinstance(policy.features_extractor, FlattenExtractor), "only the default MLP policy is supported"
    mods = list(policy.mlp_extractor.policy_net)
    layers, i = [], 0
    while i < len(mods):
        lin = mods[i]
        assert isinstance(lin, nn.Linear), mods[i]
        act = "none"
        if i + 1 < len(mods):
            assert isinstance(mods[i + 1], nn.Tanh), f"hidden activation must be Tanh, got {mods[i + 1]}"
            act, i = "tanh", i + 1
        layers.append((lin, act))
        i += 1
    layers.append((policy.action_net, "none"))
    return layers


def export(model, obs_rms, clip_obs, eps, out_dir, meta=None, n_ref=64, seed=0, tol=1e-5):
    """model: SB3 PPO; obs_rms: VecNormalize.obs_rms (mean, var). Writes out_dir/policy.{json,onnx}, policy_state_dict.pt."""
    import numpy as np
    import torch
    os.makedirs(out_dir, exist_ok=True)
    policy = model.policy
    layers = _actor_layers(policy)
    mean = np.asarray(obs_rms.mean, dtype=np.float64)
    var = np.asarray(obs_rms.var, dtype=np.float64)
    lo, hi = float(model.action_space.low.min()), float(model.action_space.high.max())
    assert np.all(model.action_space.low == lo) and np.all(model.action_space.high == hi)
    # reference pairs from SB3 itself: raw obs around the training distribution (incl. some beyond the clip)
    rng = np.random.default_rng(seed)
    ref_obs = mean + np.sqrt(var + eps) * rng.normal(0.0, 1.5, size=(n_ref, mean.size))
    norm = np.clip((ref_obs - mean) / np.sqrt(var + eps), -clip_obs, clip_obs)   # = VecNormalize.normalize_obs
    ref_act, _ = model.predict(norm.astype(np.float32), deterministic=True)
    spec = {"format": "gurdy4-mlp-v1", "obs_mean": mean.tolist(), "obs_var": var.tolist(), "eps": float(eps),
            "clip_obs": float(clip_obs), "action_clip": [lo, hi],
            "layers": [{"w": lin.weight.detach().double().cpu().numpy().tolist(),
                        "b": lin.bias.detach().double().cpu().numpy().tolist(), "act": act} for lin, act in layers],
            "meta": {**(meta or {}), "numpy": np.__version__, "torch": torch.__version__,
                     "sb3": __import__("stable_baselines3").__version__},
            "ref_obs": ref_obs.tolist(), "ref_act": np.asarray(ref_act, dtype=np.float64).tolist()}
    json.dump(spec, open(os.path.join(out_dir, "policy.json"), "w"))

    class Exported(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.register_buffer("mean", torch.tensor(mean, dtype=torch.float32))
            self.register_buffer("std", torch.tensor(np.sqrt(var + eps), dtype=torch.float32))
            self.net = torch.nn.Sequential(*[m for lin, act in layers for m in ([lin, torch.nn.Tanh()] if act == "tanh" else [lin])])

        def forward(self, obs):
            x = torch.clamp((obs - self.mean) / self.std, -clip_obs, clip_obs)
            return torch.clamp(self.net(x), lo, hi)

    mod = Exported().cpu().eval()
    torch.save({k: v.detach().cpu().clone() for k, v in mod.state_dict().items()},
               os.path.join(out_dir, "policy_state_dict.pt"))
    dummy = torch.zeros(1, mean.size, dtype=torch.float32)
    kw = dict(input_names=["obs"], output_names=["action"], dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
              opset_version=17)
    try:
        try:
            torch.onnx.export(mod, (dummy,), os.path.join(out_dir, "policy.onnx"), dynamo=False, **kw)
        except TypeError:                                          # older torch: no dynamo argument
            torch.onnx.export(mod, (dummy,), os.path.join(out_dir, "policy.onnx"), **kw)
    except Exception as e:                                         # keep the json export; report the ONNX failure
        print(f"[export] ONNX export failed ({type(e).__name__}: {e}); policy.json is still valid", flush=True)
    from policy_runtime import check
    res, ok = check(out_dir, "all", tol)
    spec["meta"]["self_check"] = {k: float(v) for k, v in res.items()}
    json.dump(spec, open(os.path.join(out_dir, "policy.json"), "w"))
    if not ok:
        raise RuntimeError(f"export self-check failed (tol {tol}): {res}")
    return res


def export_ckpt(ckpt, out_dir=None, tol=1e-5):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import VecNormalize
    import pickle
    vn = os.path.join(os.path.dirname(ckpt), os.path.basename(ckpt).replace("ckpt_", "vecnorm_").replace(".zip", ".pkl"))
    if os.path.basename(ckpt) == "latest.zip":
        vn = os.path.join(os.path.dirname(ckpt), "vecnorm_latest.pkl")
    with open(vn, "rb") as f:
        norm: VecNormalize = pickle.load(f)                         # no env needed for the statistics
    run = os.path.dirname(os.path.dirname(os.path.abspath(ckpt)))
    cfg = json.load(open(os.path.join(run, "config.json"))) if os.path.exists(os.path.join(run, "config.json")) else {}
    model = PPO.load(ckpt, device="cpu")
    name = os.path.splitext(os.path.basename(ckpt))[0]
    out_dir = out_dir or os.path.join(run, "export", name)
    meta = {"reward": cfg.get("reward", "v5"), "crawl": cfg.get("crawl", "v1"), "num_timesteps": int(model.num_timesteps),
            "source": os.path.basename(ckpt)}
    return out_dir, export(model, norm.obs_rms, norm.clip_obs, norm.epsilon, out_dir, meta, tol=tol)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ckpt")
    ap.add_argument("--run")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    cks = [a.ckpt] if a.ckpt else sorted(glob.glob(os.path.join(a.run, "checkpoints", "ckpt_*.zip")))
    for ck in cks:
        name = os.path.splitext(os.path.basename(ck))[0]
        if a.run and os.path.exists(os.path.join(a.run, "export", name, "policy.json")):
            continue
        out, res = export_ckpt(ck, a.out if a.ckpt else None)
        print(f"{ck} -> {out}  self-check {res}", flush=True)


if __name__ == "__main__":
    main()
