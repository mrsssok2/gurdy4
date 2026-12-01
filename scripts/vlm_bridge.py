#!/usr/bin/env python3
"""Host relay for the VLM landing check in Gazebo (scripts/vlm_landing_check.sh starts and stops it): answers each
req_<n>.json (+ req_<n>.png) that the container writes into DIR with resp_<n>.json from gurdy4's own Ollama on
127.0.0.1 (no port is exposed to the container). Exits when DIR/STOP exists or after --max-s seconds.

    .venv/bin/python scripts/vlm_bridge.py DIR [--url http://127.0.0.1:11436] [--model qwen2.5vl:3b] [--max-s 3600]
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_modes", "ros2_ws/src/gurdy4_walk"):
    sys.path.insert(0, str(ROOT / p))
from gurdy4_modes.landing_witness import OllamaVLM  # noqa: E402


def serve_once(d: Path, vlm) -> int:
    """Answer every pending request in d; returns how many."""
    n = 0
    for req in sorted(d.glob("req_*.json")):
        k = req.stem[4:]
        resp = d / f"resp_{k}.json"
        if resp.exists():
            continue
        t0 = time.monotonic()
        try:
            out = {"content": vlm.ask((d / f"req_{k}.png").read_bytes(), json.loads(req.read_text())["prompt"]),
                   "model": getattr(vlm, "model", "?")}
        except Exception as e:  # noqa: BLE001  the container sees the error and calls the check unavailable
            out = {"error": f"{type(e).__name__}: {e}"[:300]}
        out["relay_s"] = round(time.monotonic() - t0, 3)
        tmp = d / f".resp_{k}.json"
        tmp.write_text(json.dumps(out))
        tmp.rename(resp)
        n += 1
    return n


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dir", type=Path)
    ap.add_argument("--url", default="http://127.0.0.1:11436")
    ap.add_argument("--model", default="qwen2.5vl:3b")
    ap.add_argument("--timeout-s", type=float, default=20.0)
    ap.add_argument("--max-s", type=float, default=3600.0)
    a = ap.parse_args(argv)
    a.dir.mkdir(parents=True, exist_ok=True)
    vlm = OllamaVLM(a.url, a.model, a.timeout_s)
    t_end = time.monotonic() + a.max_s
    print(f"vlm_bridge: {a.dir} -> {a.url} {a.model}", flush=True)
    while time.monotonic() < t_end and not (a.dir / "STOP").exists():
        if serve_once(a.dir, vlm):
            print(f"vlm_bridge: answered (total {len(list(a.dir.glob('resp_*.json')))})", flush=True)
        time.sleep(0.05)
    return 0


if __name__ == "__main__":
    sys.exit(main())
