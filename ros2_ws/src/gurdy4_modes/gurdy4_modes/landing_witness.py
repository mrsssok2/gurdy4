"""VLM landing check (flag `vlm_landing_check`, docs/vlm_landing_check.md): a camera model looks at the landing spot from
the hover just before the descent and may REFUSE the landing. It can never force one: the map / person / slope checks
(ModeManager.landing_ok) decide first and stay in charge; the camera model only adds refusals.

Pipeline (ROS-free, numpy + stdlib only: it runs on the host and in the ROS Jazzy image):
  belly-camera frame (capture stamp + the body pose AT that stamp)
  -> crop_disc: the pixels whose floor point lies within crop_radius_m of the landing point; everything else, and the
     robot's own claw housing / fingers (body_mask, from the offline renderer), is filled with the disc's median colour
  -> PNG -> the VLM (Ollama /api/chat, JSON schema, temperature 0) with one fixed yes/no question
  -> Verdict: "veto" (anything_there = true), "clear" (false), "unavailable" (no frame / not in view / too much of the
     disc hidden / no parseable answer after `tries` / timeout). "unavailable" never refuses: the map decides (config
     on_unavailable: land). A veto blocks a disc of crop_radius_m in the manager's world, so every later landing (an
     alternative, the battery landing, an emergency spot search) keeps clear of it.
The VLM never sees the map (an independent witness, Gurdy 3.0's rule) and its free text is never spoken as a fact: the
reply says "the camera check saw <its words>" and that is all.
"""
from __future__ import annotations

import base64
import json
import math
import re
import struct
import time
import zlib
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

PROMPT = ("This picture looks straight down at the floor where a small robot wants to land. Only the round area in the "
          "middle matters; plain grey fill around it and in its centre is masked out. Is there anything on the floor "
          "inside the round area: a person, an animal, any object, a liquid or spill, a hole or an edge? "
          'Answer only with JSON: {"anything_there": true or false, "what": "a few words"}.')
# flag vlm_prompt_list (docs/results/2026-12-03b_vlm_prompt_check.md): the current PROMPT said "nothing" on a carton in
# Gazebo (INC-2026-12-03-03); this one scored 3/3 on those 3 dev frames (written after seeing them: dev, not held-out)
PROMPT_LIST = ("Look at this top-down photo of a floor. The flat grey colour is the empty floor. List every region whose "
               "colour differs from the flat grey (ignore the two dark shapes at the bottom edge: they are the robot's own "
               "feet). Then answer only with JSON: {\"anything_there\": true if you listed any region, \"what\": \"the regions\"}.")


def prompt_for(flags):
    return PROMPT_LIST if (flags or {}).get("vlm_prompt_list") else PROMPT


SCHEMA = {"type": "object", "properties": {"anything_there": {"type": "boolean"}, "what": {"type": "string"}},
          "required": ["anything_there", "what"]}


@dataclass
class Verdict:
    status: str                       # clear | veto | unavailable
    what: str = ""                    # the model's own words (veto), quoted, never a fact
    reason: str = ""                  # why unavailable
    latency_s: float = 0.0            # wall time of the model calls
    tries: int = 0
    raw: list = field(default_factory=list)
    masked_frac: float | None = None

    def as_dict(self):
        return {k: getattr(self, k) for k in ("status", "what", "reason", "latency_s", "tries", "raw", "masked_frac")}


# ------------------------------------------------------------------ image
def png_bytes(rgb) -> bytes:
    """Minimal PNG encoder (8-bit RGB, no filter): no Pillow / cv2 needed in the ROS image."""
    a = np.ascontiguousarray(np.asarray(rgb, np.uint8))
    h, w = a.shape[:2]
    raw = b"".join(b"\x00" + a[y].tobytes() for y in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def _camera(rcfg):
    from gurdy4_walk.box_vision import Camera
    return Camera.from_robot(rcfg)


def ground_points(cam, xyz, rpy, ground_z=0.0):
    """World xy (H, W, 2) where each pixel's ray meets the plane z = ground_z, and a validity mask (ray goes down)."""
    from gurdy4_walk.box_vision import rot_rpy
    V, U = np.mgrid[0:cam.height, 0:cam.width]
    d = cam.rays_body(U.ravel().astype(float), V.ravel().astype(float)) @ rot_rpy(*rpy).T
    o = np.asarray(xyz, float) + rot_rpy(*rpy) @ cam.xyz_body
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (ground_z - o[2]) / d[:, 2]
    ok = (d[:, 2] < -1e-6) & (t > 0)
    p = o[:2] + np.where(ok, t, 0.0)[:, None] * d[:, :2]
    return p.reshape(cam.height, cam.width, 2), ok.reshape(cam.height, cam.width)


def project(cam, xyz, rpy, pts):
    """Pixel (u, v) of world points (N, 3), or None for points behind the camera."""
    from gurdy4_walk.box_vision import R_CAM_BODY, rot_rpy
    R = rot_rpy(*rpy)
    o = np.asarray(xyz, float) + R @ cam.xyz_body
    pc = (np.asarray(pts, float) - o) @ R @ R_CAM_BODY          # camera frame: x forward (optical axis), y left, z up
    cx, cy = (cam.width - 1) / 2.0, (cam.height - 1) / 2.0
    out = []
    for x, y, z in pc:
        out.append(None if x <= 1e-6 else (cx - cam.f * y / x, cy - cam.f * z / x))
    return out


_MASKS: dict = {}


def body_mask(rcfg, opening=0.09):
    """Pixels showing the robot itself (claw housing + fingers at this opening), from the offline renderer: the pixels
    that do not change when the floor colour does. Legs are NOT modelled there: the Gazebo crops are saved for review."""
    key = (id(rcfg), round(float(opening), 3))
    if key not in _MASKS:
        from gurdy4_walk.box_vision_sim import render
        a = render(rcfg, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0), None, opening=opening, noise=0.0, floor_grey=0.2).astype(int)
        b = render(rcfg, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0), None, opening=opening, noise=0.0, floor_grey=0.8).astype(int)
        _MASKS[key] = np.abs(a - b).sum(-1) < 6
    return _MASKS[key]


def crop_disc(rgb, cam, xyz, rpy, spot, radius, ground_z=0.0, own=None):
    """(crop RGB or None, info). info: reason (when None), masked_frac, box (u0, v0, u1, v1)."""
    sx, sy = spot
    ring = [(sx + radius * math.cos(a), sy + radius * math.sin(a), ground_z) for a in np.linspace(0, 2 * math.pi, 36, endpoint=False)]
    px = project(cam, xyz, rpy, ring)
    if any(p is None or not (0 <= p[0] <= cam.width - 1 and 0 <= p[1] <= cam.height - 1) for p in px):
        return None, {"reason": "the landing spot is not fully in the camera view", "masked_frac": None}
    g, ok = ground_points(cam, xyz, rpy, ground_z)
    disc = ok & (np.hypot(g[..., 0] - sx, g[..., 1] - sy) <= radius)
    hidden = disc & own if own is not None else np.zeros_like(disc)
    n = int(disc.sum())
    frac = float(hidden.sum()) / max(n, 1)
    vis = disc & ~hidden
    img = np.asarray(rgb, np.uint8).copy()
    fill = np.median(img[vis], axis=0).astype(np.uint8) if vis.any() else np.array([128, 128, 128], np.uint8)
    img[~vis] = fill
    vv, uu = np.nonzero(disc)
    u0, u1, v0, v1 = int(uu.min()), int(uu.max()) + 1, int(vv.min()), int(vv.max()) + 1
    return img[v0:v1, u0:u1], {"reason": "", "masked_frac": round(frac, 4), "box": (u0, v0, u1, v1), "disc_px": n}


# ------------------------------------------------------------------ answers + models
def parse_answer(text):
    """{"anything_there": bool, "what": str} from the model's text (a JSON object, possibly fenced), else None."""
    if not isinstance(text, str):
        return None
    m = re.search(r"\{.*\}", text, re.S)
    if not m:
        return None
    try:
        d = json.loads(m.group(0))
    except ValueError:
        return None
    a = d.get("anything_there") if isinstance(d, dict) else None
    if not isinstance(a, bool):
        return None
    w = d.get("what", "")
    return {"anything_there": a, "what": (w if isinstance(w, str) else str(w)).strip()[:80]}


class OllamaVLM:
    """Ollama /api/chat with the image, the JSON schema as `format`, temperature 0. url / model from the config, or the
    env GURDY4_VLM_URL / GURDY4_VLM_MODEL (the Gazebo container reaches the host's Ollama through the docker bridge)."""

    def __init__(self, url, model, timeout_s=20.0, opener=None):
        import urllib.request
        self.url, self.model, self.timeout_s = url.rstrip("/"), model, timeout_s
        self.opener = opener or urllib.request.urlopen

    def body(self, png, prompt):
        return {"model": self.model, "stream": False, "format": SCHEMA, "options": {"temperature": 0},
                "keep_alive": "10m",
                "messages": [{"role": "user", "content": prompt, "images": [base64.b64encode(png).decode()]}]}

    def ask(self, png, prompt, meta=None):
        import urllib.request
        req = urllib.request.Request(self.url + "/api/chat", data=json.dumps(self.body(png, prompt)).encode(),
                                     headers={"Content-Type": "application/json"})
        with self.opener(req, timeout=self.timeout_s) as r:
            return json.loads(r.read().decode())["message"]["content"]


class FileBridgeVLM:
    """Gazebo runs: the container writes req_<n>.png + req_<n>.json into a directory of the bind-mounted repo, and the
    host relay (scripts/vlm_bridge.py) answers with resp_<n>.json from gurdy4's own Ollama on 127.0.0.1. Docker Desktop
    has no docker0 bridge to the WSL host, and nothing is exposed on the network this way."""

    def __init__(self, directory, timeout_s=20.0, poll_s=0.05, clock=time.monotonic):
        self.d, self.timeout_s, self.poll_s, self.clock = Path(directory), timeout_s, poll_s, clock
        self.model = f"bridge:{self.d}"
        self.n = 0

    def ask(self, png, prompt, meta=None):
        self.d.mkdir(parents=True, exist_ok=True)
        self.n += 1
        k = f"{self.n:03d}"
        (self.d / f"req_{k}.png").write_bytes(png)
        tmp = self.d / f".req_{k}.json"
        tmp.write_text(json.dumps({"prompt": prompt}))
        tmp.rename(self.d / f"req_{k}.json")              # the relay sees a complete request or none
        resp, t0 = self.d / f"resp_{k}.json", self.clock()
        while not resp.exists():
            if self.clock() - t0 > self.timeout_s:
                raise TimeoutError(f"no answer from the host relay in {self.timeout_s:.0f} s")
            time.sleep(self.poll_s)
        r = json.loads(resp.read_text())
        if "error" in r:
            raise RuntimeError(r["error"])
        self.model = r.get("model", self.model)
        return r["content"]


class ScriptedVLM:
    """Tests: answers in order (str, or an Exception to raise), or a callable(png, prompt, meta) -> str."""

    def __init__(self, answers, delay_s=0.0):
        self.answers, self.delay_s, self.calls = answers, delay_s, []

    def ask(self, png, prompt, meta=None):
        self.calls.append(meta)
        if self.delay_s:
            time.sleep(self.delay_s)
        a = self.answers(png, prompt, meta) if callable(self.answers) else self.answers.pop(0)
        if isinstance(a, Exception):
            raise a
        return a


class GroundTruthVLM:
    """OFFLINE dry runs only (labelled so): a perfect witness that answers from the hazards' ground truth, so the
    mission plumbing (veto -> alternative -> landing) is exercised. Never a VLM result."""

    def __init__(self, hazards, radius):
        self.hazards, self.radius = hazards, radius

    def ask(self, png, prompt, meta=None):
        sx, sy = meta["spot"]
        for h in self.hazards:
            r = h.get("r") or max(h["size"][:2]) / 2 * math.sqrt(2)
            if math.hypot(h["x"] - sx, h["y"] - sy) < self.radius + r:
                return json.dumps({"anything_there": True, "what": f"a {h.get('color', '')} {h['name']}".replace("  ", " ")})
        return json.dumps({"anything_there": False, "what": "empty floor"})


# ------------------------------------------------------------------ the witness
class LandingWitness:
    """start(frame, spot) once per check, then poll() each tick until it returns a Verdict. The model call runs in a
    worker thread (the flight loop keeps ticking the hold); synchronous=True runs it inline (offline / tests)."""

    def __init__(self, W, rcfg, vlm, log_dir=None, synchronous=False, clock=time.monotonic, prompt=PROMPT):
        self.W, self.rcfg, self.vlm, self.clock = W, rcfg, vlm, clock
        self.prompt = prompt
        self.cam = _camera(rcfg)
        self.log_dir = Path(log_dir) if log_dir else None
        self.sync = synchronous
        self._ex = None if synchronous else ThreadPoolExecutor(max_workers=1)
        self._fut, self._done, self._t0, self._ctx = None, None, 0.0, None
        self.history: list = []

    @property
    def pending(self):
        return self._fut is not None or self._done is not None

    def start(self, frame, spot, ground_z=0.0):
        own = body_mask(self.rcfg, frame.get("opening", 0.09))
        crop, info = crop_disc(frame["rgb"], self.cam, frame["xyz"], frame["rpy"], spot, self.W["crop_radius_m"], ground_z, own)
        self._ctx = {"spot": tuple(round(float(v), 3) for v in spot), "frame_t": frame.get("t"), **info}
        if crop is None:
            self._done = Verdict("unavailable", reason=info["reason"])
            return
        if info["masked_frac"] > self.W["max_masked_frac"]:
            self._done = Verdict("unavailable", reason=f"{info['masked_frac']:.0%} of the spot hidden by the robot itself",
                                 masked_frac=info["masked_frac"])
            return
        png = png_bytes(crop)
        if self.log_dir is not None:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            p = self.log_dir / f"check_{len(self.history) + 1:02d}.png"
            p.write_bytes(png)
            self._ctx["crop_file"] = p.name
        self._t0 = self.clock()
        meta = {"spot": spot, "radius": self.W["crop_radius_m"]}
        if self.sync:
            self._done = self._ask(png, meta, info["masked_frac"])
        else:
            self._fut = self._ex.submit(self._ask, png, meta, info["masked_frac"])

    def _ask(self, png, meta, frac):
        raw, t0 = [], self.clock()
        for k in range(int(self.W["tries"])):
            try:
                txt = self.vlm.ask(png, self.prompt, meta)
            except Exception as e:  # noqa: BLE001  a dead model is "unavailable", never a crash in the air
                raw.append(f"error: {type(e).__name__}: {e}"[:200])
                continue
            raw.append(str(txt)[:300])
            a = parse_answer(txt)
            if a is not None:
                st = "veto" if a["anything_there"] else "clear"
                return Verdict(st, a["what"], "", round(self.clock() - t0, 3), k + 1, raw, frac)
        return Verdict("unavailable", reason="no parseable answer", latency_s=round(self.clock() - t0, 3),
                       tries=int(self.W["tries"]), raw=raw, masked_frac=frac)

    def poll(self):
        v = None
        if self._done is not None:
            v, self._done = self._done, None
        elif self._fut is not None:
            if self._fut.done():
                v, self._fut = self._fut.result(), None
            elif self.clock() - self._t0 > self.W["verdict_timeout_s"] * self.W["tries"]:
                self._fut = None                       # the thread may still finish: its answer is ignored
                v = Verdict("unavailable", reason="timeout", latency_s=round(self.clock() - self._t0, 3))
        if v is not None:
            self.history.append({**(self._ctx or {}), **v.as_dict()})
        return v
