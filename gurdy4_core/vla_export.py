"""Grasp VLA demos -> LeRobot frames, pure part (no LeRobot import; scripts/vla_to_lerobot.py writes the dataset on the
box). Pattern copied from Gurdy 3.0 gurdy_core.vla_export. Only simulator ground-truth successes with a demo seed
(< SEED_MAX), >= MIN_FRAMES rows, and rows at record_hz in SIM time are selected."""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from .vla_record import SEED_MAX

MIN_FRAMES = 10
RECORDED_STATE = ["claw_ex", "claw_ey", "yaw_err", "claw_opening"]
# INC-2026-12-04-01: claw_opening is NaN in every row of the 2026-12-03 Gazebo demos (vla_grasp_v1): the v1 dataset uses
# the three finite columns (the grip state is in the action's grip_cmd). Recordings after the fix carry the opening.
STATE_COLS = [0, 1, 2]
STATE_NAMES = [RECORDED_STATE[i] for i in STATE_COLS]
ACTION_NAMES = ["shift_dx", "shift_dy", "shift_dyaw", "grip_cmd", "lift_cmd"]
# our camera key -> the policy's (lerobot/smolvla_base expects camera1..3; Gurdy 3.0 INC-20261203-05: every consumer
# must feed images through to_policy_keys with the same map the training used)
CAMERA_MAP = {"observation.images.belly": "observation.images.camera1"}


def _episodes(roots):
    for root in roots:
        yield from sorted(Path(root).glob("*/meta.json"))


def _classify(meta_path) -> str:
    meta = json.loads(meta_path.read_text())
    if not meta.get("success"):
        return "fail"
    seed = meta.get("plan_seed", -1)
    if seed is None or not 0 <= int(seed) < SEED_MAX:
        return "seed"
    rows = [json.loads(x) for x in (meta_path.parent / "steps.jsonl").read_text().splitlines() if x.strip()]
    if len(rows) < MIN_FRAMES:
        return "short"
    if any(not math.isfinite(float(r["state"][i])) for r in rows for i in STATE_COLS) or \
            any(not math.isfinite(float(v)) for r in rows for v in r["action"]):
        return "nonfinite"
    span = float(rows[-1]["t"]) - float(rows[0]["t"])
    hz = float(meta.get("record_hz") or 10.0)
    if span <= 0 or abs((len(rows) - 1) / span / hz - 1) > 0.25:
        return "rate"
    return "ok"


def select_episodes(roots) -> list:
    return [m.parent for m in _episodes(roots) if _classify(m) == "ok"]


def selection_report(roots) -> dict:
    out = {"recorded": 0, "success": 0, "selected": 0, "rejected_seed": 0, "rejected_short": 0, "rejected_rate": 0,
           "rejected_nonfinite": 0}
    for m in _episodes(roots):
        c = _classify(m)
        out["recorded"] += 1
        out["success"] += c != "fail"
        for k in ("seed", "short", "rate", "nonfinite"):
            out[f"rejected_{k}"] += c == k
        out["selected"] += c == "ok"
    return out


def episode_frames(ep_dir):
    """Yield {t, state, action, belly (relative path), task}; a missing image repeats the previous one; frames start at
    the first row with an image."""
    ep_dir = Path(ep_dir)
    meta = json.loads((ep_dir / "meta.json").read_text())
    rows = [json.loads(x) for x in (ep_dir / "steps.jsonl").read_text().splitlines() if x.strip()]
    last, t0 = None, None
    for r in rows:
        last = r.get("belly") or last
        if last is None:
            continue
        t0 = float(r["t"]) if t0 is None else t0
        st = np.array([r["state"][i] for i in STATE_COLS], dtype=np.float32)
        ac = np.array(r["action"], dtype=np.float32)
        if not (np.isfinite(st).all() and np.isfinite(ac).all()):
            raise ValueError(f"{ep_dir.name} row {r.get('k')}: non-finite state / action (INC-2026-12-04-01)")
        yield {"t": round(float(r["t"]) - t0, 3), "state": st, "action": ac, "belly": last, "task": meta.get("instruction", "")}


def split(names, val_frac: float = 0.1) -> dict:
    out = {"train": [], "val": []}
    for n in sorted(names):
        h = int(hashlib.sha256(str(n).encode()).hexdigest()[:8], 16) / 0xFFFFFFFF
        out["val" if h < val_frac else "train"].append(n)
    return out


def to_policy_keys(obs: dict, policy_image_keys) -> dict:
    out = {}
    for k, v in obs.items():
        nk = CAMERA_MAP.get(k, k)
        if k in CAMERA_MAP and nk not in policy_image_keys:
            raise KeyError(f"{k} -> {nk}: not an image input of this policy ({sorted(policy_image_keys)})")
        out[nk] = v
    return out


def rename_map_json() -> str:
    return json.dumps(CAMERA_MAP)


def lerobot_features(h: int, w: int, videos: bool = True) -> dict:
    img = {"dtype": "video" if videos else "image", "shape": (h, w, 3), "names": ["height", "width", "channels"]}
    return {"observation.images.belly": img,
            "observation.state": {"dtype": "float32", "shape": (len(STATE_NAMES),), "names": STATE_NAMES},
            "action": {"dtype": "float32", "shape": (len(ACTION_NAMES),), "names": ACTION_NAMES}}
