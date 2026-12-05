#!/usr/bin/env python3
"""Drive the live robot website (scripts/start_web_robot.sh) through HTTP with gurdy4_web.check.steps:
"fly to the blue barrel" (+ yes), "land", "take off", E-STOP in the air. Writes OUT/check.json; exit 0 = PASS.
    python3 scripts/web_robot_check.py --port 8090 --token T --out results/web_robot_check/<stamp>"""
import argparse
import json
import sys
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gurdy4_web.check import steps  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--token", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--up-timeout", type=float, default=900)
    ap.add_argument("--start-pid", type=int, default=0, help="give up at once when the start script has exited")
    a = ap.parse_args()
    base, H = f"http://127.0.0.1:{a.port}", {"X-Token": a.token, "Content-Type": "application/json"}

    def call(path, body=None):
        req = urllib.request.Request(base + path, None if body is None else json.dumps(body).encode(), H)
        with urllib.request.urlopen(req, timeout=60) as r:
            return json.loads(r.read())
    t0 = time.time()
    import os
    while time.time() - t0 < a.up_timeout:
        if a.start_pid:
            try:
                os.kill(a.start_pid, 0)
            except OSError:
                print("NOT RUN: the start script exited before the website answered (see its log)")
                return 3
        try:
            call("/api/health")
            if call("/api/state")["status"]["backend"] == "gazebo":
                break
        except Exception:                                        # noqa: BLE001 not up yet
            pass
        time.sleep(5)
    else:
        print("NOT RUN: the robot website did not come up")
        return 3
    tl = []

    def state():
        s = call("/api/state")["status"]
        tl.append({k: s[k] for k in ("t", "mode", "x", "y", "z", "busy")})
        return s

    def wait(pred, timeout_s):
        t1 = time.time()
        s = state()
        while not pred(s) and time.time() - t1 < timeout_s:
            time.sleep(1.0)
            s = state()
        return s
    ok, log = steps(lambda t: call("/api/say", {"text": t})["reply"], lambda: call("/api/estop", {})["reply"], state, wait)
    chat = call("/api/state")["chat"]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "check.json").write_text(json.dumps({"pass": ok, "checks": log, "chat": chat, "timeline": tl}, indent=1))
    for x in log:
        print(("PASS " if x["ok"] else "FAIL ") + x["check"], json.dumps(x["detail"])[:140])
    print("WEB_ROBOT_CHECK", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
