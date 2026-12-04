#!/usr/bin/env python3
"""Gurdy 4.0 grasp VLA policy server (flag vla_grasp). ADAPTED COPY of Gurdy 3.0 scripts/vla_server.py (read-only
reference): one belly camera (observation.images.belly -> camera1), state 3 (claw_ex, claw_ey, yaw_err), action 5
(shift_dx, shift_dy, shift_dyaw, grip_cmd, lift_cmd: the first 5 of the policy's padded output). Runs in Gurdy 3.0's
VLA image (used read-only; its LD_LIBRARY_PATH cuDNN fix and bf16 are what fit the 6 GB GPU). Original header:
VLA policy server for the held-out grasp eval (docs/results/vla_eval.md). Runs in gurdy3/vla:cuda:

    docker run --rm --gpus all --name gurdy3_vla_server -p 127.0.0.1:18777:18777 -v $PWD:/w:ro -v $PWD/models/vla:/models:ro \
        -v ~/hf_cache:/hf gurdy3/vla:cuda python3 /w/scripts/vla_server.py --checkpoint /models/vla_v1/runs/vla_v1/checkpoints/last/pretrained_model

stdlib HTTP, one client (scripts/grasp_test.py --controller vla):
  GET  /health                -> {"ok": true, "checkpoint", "dtype", "image_keys"}
  POST /reset                 -> clears the action queue (new episode)
  POST /act  {"task", "state": [6], "body": {"h","w","b64"}, "wrist": {...}}  (raw uint8 RGB, HxWx3)
                              -> {"action": [6], "ms": float}
Same loading / dtype / camera mapping (gurdy_core.vla_export.CAMERA_MAP + to_policy_keys) / preprocessing as
scripts/vla_infer_check.py, so the runtime check measured this path."""
from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from gurdy4_core.vla_export import ACTION_NAMES, CAMERA_MAP, STATE_NAMES, to_policy_keys  # noqa: E402


def decode_image(d) -> np.ndarray:
    a = np.frombuffer(base64.b64decode(d["b64"]), dtype=np.uint8)
    return a.reshape(int(d["h"]), int(d["w"]), 3)


class Policy:
    def __init__(self, checkpoint, device="cuda", dtype="bf16", threads=2):
        import torch
        torch.set_num_threads(threads)
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
        self.torch = torch
        self.dev = torch.device(device)
        self.dtype = torch.bfloat16 if dtype == "bf16" else torch.float32
        self.policy = SmolVLAPolicy.from_pretrained(checkpoint)
        self.policy.to(self.dev)
        if self.dtype != torch.float32:
            self.policy.to(self.dtype)
        self.policy.eval()
        self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=checkpoint,   # device of THIS run (INC-20261203-12)
                                                       preprocessor_overrides={"device_processor": {"device": str(self.dev)}})
        feats = self.policy.config.input_features
        self.img_keys = [k for k in feats if k.startswith("observation.image")]
        self.checkpoint, self.dtype_name = checkpoint, dtype

    def reset(self):
        self.policy.reset()

    def act(self, req) -> list:
        torch = self.torch
        b = {"task": str(req.get("task") or "pick up the box under you"),
             "observation.state": torch.tensor([float(v) for v in req["state"]], dtype=torch.float32)}
        if len(req["state"]) != len(STATE_NAMES):
            raise ValueError(f"state has {len(req['state'])} values, the policy was trained on {len(STATE_NAMES)}")
        for ours in CAMERA_MAP:                                     # observation.images.belly
            key = ours.rsplit(".", 1)[1]
            img = decode_image(req[key])
            b[ours] = torch.from_numpy(img.copy()).permute(2, 0, 1).float() / 255.0
        b = to_policy_keys(b, self.img_keys)
        x = {k: (v.unsqueeze(0).to(self.dev) if torch.is_tensor(v) else v) for k, v in b.items()}
        x = self.pre(x)
        x = {k: (v.to(self.dtype) if torch.is_tensor(v) and v.is_floating_point() else v) for k, v in x.items()}
        with torch.inference_mode(), torch.autocast(self.dev.type, dtype=self.dtype, enabled=self.dtype != torch.float32):   # INC-20261203-16
            a = self.policy.select_action(x)
        # INC-2026-12-04-02: the checkpoint config keeps smolvla_base's 6-dim action (our dataset has 5: the 6th output is
        # padding the loss never saw); the unnormalizer has the dataset's 5-dim stats -> slice BEFORE unnormalizing
        a = a[..., :len(ACTION_NAMES)]
        a = self.post(a)
        out = [float(v) for v in a.float().reshape(-1).cpu().numpy()[:len(ACTION_NAMES)]]
        if len(out) != len(ACTION_NAMES) or not all(np.isfinite(out)):
            raise ValueError(f"policy output not {len(ACTION_NAMES)} finite values: {out}")
        return out


def make_handler(pol):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                return self._send(200, {"ok": True, "checkpoint": pol.checkpoint, "dtype": pol.dtype_name, "image_keys": pol.img_keys})
            self._send(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                req = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/reset":
                    pol.reset()
                    return self._send(200, {"ok": True})
                if self.path == "/act":
                    t0 = time.perf_counter()
                    a = pol.act(req)
                    return self._send(200, {"action": a, "ms": round((time.perf_counter() - t0) * 1000, 2)})
                self._send(404, {"error": "not found"})
            except Exception as e:                                   # noqa: BLE001
                self._send(500, {"error": repr(e)})
    return H


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--dtype", default="bf16", choices=["bf16", "fp32"])
    ap.add_argument("--port", type=int, default=18777)
    a = ap.parse_args(argv)
    pol = Policy(a.checkpoint, a.device, a.dtype)
    print(f"vla_server ready: {a.checkpoint} {a.dtype} images {pol.img_keys}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", a.port), make_handler(pol)).serve_forever()


if __name__ == "__main__":
    main()
