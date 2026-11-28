#!/usr/bin/env python3
"""Run an exported Gurdy 4.0 walking policy WITHOUT stable-baselines3, torch or a particular numpy (rl/policy_export.py
writes the export). This is the only loader the eval and any ROS gait node may use for a policy trained elsewhere
(Colab: numpy 2.5 / sb3 2.9 pickles do not load in the ROS 2 Jazzy image with numpy 1.26).

Export directory:
  policy.json   format "gurdy4-mlp-v1": observation normalisation (mean, var, eps, clip) folded in, the actor MLP
                (plain float lists, tanh hidden layers), the action clip, meta (reward, crawl, steps), and reference
                pairs (ref_obs -> ref_act computed by SB3's own predict(deterministic=True) at export time)
  policy.onnx   the same function (raw observation -> action); optional backend
  policy_state_dict.pt   torch tensors of the same layers (for torch users; not needed here)

Backends, all from the same numbers: "onnx" (onnxruntime, if installed), "numpy" (any numpy version, no pickles),
"python" (pure Python, no third-party package at all).

    python3 rl/policy_runtime.py --check EXPORT_DIR [--backend all|onnx|numpy|python] [--tol 1e-5]
"""
from __future__ import annotations

import json
import math
import os
import sys

FORMAT = "gurdy4-mlp-v1"


class Policy:
    def __init__(self, export_dir: str, backend: str = "auto"):
        self.dir = export_dir
        self.spec = json.load(open(os.path.join(export_dir, "policy.json")))
        if self.spec.get("format") != FORMAT:
            raise ValueError(f"not a {FORMAT} export: {export_dir}")
        self.meta = self.spec.get("meta", {})
        self.n_obs = len(self.spec["obs_mean"])
        if backend == "auto":
            backend = next(b for b in ("onnx", "numpy", "python") if b in available_backends(export_dir))
        self.backend = backend
        s = self.spec
        self._std = [math.sqrt(v + s["eps"]) for v in s["obs_var"]]
        if backend == "onnx":
            import onnxruntime as ort
            self._sess = ort.InferenceSession(os.path.join(export_dir, "policy.onnx"), providers=["CPUExecutionProvider"])
            self._in = self._sess.get_inputs()[0].name
        elif backend == "numpy":
            import numpy as np
            self._np = np
            self._layers = [(np.asarray(L["w"], dtype=np.float64), np.asarray(L["b"], dtype=np.float64), L["act"])
                            for L in s["layers"]]
            self._mean = np.asarray(s["obs_mean"], dtype=np.float64)
            self._stdv = np.asarray(self._std, dtype=np.float64)
        elif backend != "python":
            raise ValueError(f"unknown backend {backend}")

    def act(self, obs):
        """Raw (un-normalised) observation (sequence of n_obs floats) -> action list (clipped to the action bounds)."""
        s = self.spec
        lo, hi = s["action_clip"]
        clip = s["clip_obs"]
        if self.backend == "onnx":
            import numpy as np
            out = self._sess.run(None, {self._in: np.asarray([obs], dtype=np.float32)})[0][0]
            return [float(v) for v in out]
        if self.backend == "numpy":
            np = self._np
            x = np.clip((np.asarray(obs, dtype=np.float64) - self._mean) / self._stdv, -clip, clip)
            for w, b, act in self._layers:
                x = w @ x + b
                if act == "tanh":
                    x = np.tanh(x)
            return [float(v) for v in np.clip(x, lo, hi)]
        x = [min(clip, max(-clip, (o - m) / sd)) for o, m, sd in zip(obs, s["obs_mean"], self._std)]
        for L in s["layers"]:
            x = [sum(wi * xi for wi, xi in zip(row, x)) + bi for row, bi in zip(L["w"], L["b"])]
            if L["act"] == "tanh":
                x = [math.tanh(v) for v in x]
        return [min(hi, max(lo, v)) for v in x]


def available_backends(export_dir: str):
    out = []
    try:
        import onnxruntime  # noqa: F401
        if os.path.exists(os.path.join(export_dir, "policy.onnx")):
            out.append("onnx")
    except ImportError:
        pass
    try:
        import numpy  # noqa: F401
        out.append("numpy")
    except ImportError:
        pass
    out.append("python")
    return out


def check(export_dir: str, backend: str = "all", tol: float = 1e-5):
    """Max |action - SB3 reference action| per backend over the stored reference pairs. Returns {backend: err}."""
    spec = json.load(open(os.path.join(export_dir, "policy.json")))
    backends = available_backends(export_dir) if backend == "all" else [backend]
    res = {}
    for b in backends:
        p = Policy(export_dir, b)
        err = 0.0
        for o, a_ref in zip(spec["ref_obs"], spec["ref_act"]):
            err = max(err, max(abs(x - y) for x, y in zip(p.act(o), a_ref)))
        res[b] = err
    return res, all(e <= tol for e in res.values())


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", required=True, metavar="EXPORT_DIR")
    ap.add_argument("--backend", default="all")
    ap.add_argument("--tol", type=float, default=1e-5)
    a = ap.parse_args(argv)
    res, ok = check(a.check, a.backend, a.tol)
    try:
        import numpy
        npv = numpy.__version__
    except ImportError:
        npv = "none"
    print(f"python {sys.version.split()[0]}, numpy {npv}; {a.check}")
    for b, e in res.items():
        print(f"  {b:7s} max |a - a_sb3| = {e:.2e}  {'OK' if e <= a.tol else 'FAIL'} (tol {a.tol:g})")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
