#!/usr/bin/env python3
"""CPU / GPU inference check of the grasp VLA checkpoint on recorded TRAIN frames (not held-out): loads the policy the
same way as scripts/vla_server.py, runs N frames of one recorded episode, prints the action, its shape, finiteness, the
teacher's recorded action, and the time per call.
    python3 scripts/vla_infer_check.py --checkpoint CKPT --episode EP_DIR [--device cpu --dtype fp32] [--n 3]"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vla_server import Policy  # noqa: E402

from gurdy4_core import vla_export as X  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--episode", required=True)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--dtype", default="fp32")
    ap.add_argument("--n", type=int, default=3)
    a = ap.parse_args()
    from PIL import Image
    t0 = time.perf_counter()
    pol = Policy(a.checkpoint, a.device, a.dtype, threads=4)
    print(f"loaded in {time.perf_counter() - t0:.1f} s; image keys {pol.img_keys}", flush=True)
    ep = Path(a.episode)
    frames = list(X.episode_frames(ep))
    pol.reset()
    out = []
    for f in frames[:a.n]:
        img = np.asarray(Image.open(ep / f["belly"]).convert("RGB"))
        import base64
        req = {"state": [float(v) for v in f["state"]], "belly": {"h": img.shape[0], "w": img.shape[1],
                                                                   "b64": base64.b64encode(img.tobytes()).decode()}}
        t1 = time.perf_counter()
        act = pol.act(req)
        ms = (time.perf_counter() - t1) * 1000
        out.append({"action": [round(v, 5) for v in act], "teacher": [round(float(v), 5) for v in f["action"]], "ms": round(ms, 1)})
        print(json.dumps(out[-1]), flush=True)
    ok = all(len(o["action"]) == len(X.ACTION_NAMES) and all(np.isfinite(o["action"])) for o in out)
    print("INFER_CHECK", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
