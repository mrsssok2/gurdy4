"""Gurdy 4.0 web UI server (flag web_ui, off): standard library only, Gurdy 3.0's mission-control pattern (one shared
token, static files public, every /api route except /api/health needs the token). The page polls /api/state (no
WebSocket: one local user). Voice only when a Gurdy 3.0 speech service answers (GURDY4_SPEECH_URL); text always works.
    python -m gurdy4_web.server --flags web_ui ...      (scripts/start_web.sh does this)"""
from __future__ import annotations

import argparse
import hmac
import json
import mimetypes
import os
import secrets
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

APP = Path(__file__).resolve().parent / "app"
MAX_BODY = 2_100_000
MAX_TEXT = 300


def make_server(host, token: str, flags: dict, port: int = 8090, bind: str = "127.0.0.1", speech=None,
                speech_url: str = "http://127.0.0.1:8770"):
    if not flags.get("web_ui"):
        raise RuntimeError("flag web_ui is off (config/flags.yaml): turn it on for this run only (scripts/start_web.sh)")
    if getattr(host, "backend", "numpy") == "gazebo" and not flags.get("web_gazebo"):
        raise RuntimeError("flag web_gazebo is off: the Gazebo backend is only for scripts/start_web_robot.sh")
    from .speech import Voice
    voice = Voice(host, speech, flags, speech_url)       # flag web_voice + a live speech service, else off with the reason

    class H(BaseHTTPRequestHandler):
        server_version = "gurdy4-web"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            b = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(b)

        def _auth(self):
            if hmac.compare_digest(self.headers.get("X-Token", ""), token):
                return True
            self._send(401, {"error": "bad token"})
            return False

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n > MAX_BODY:
                raise ValueError("body too large")
            return self.rfile.read(n) if n else b""

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/health":
                return self._send(200, {"ok": True})
            if path == "/api/state":
                if not self._auth():
                    return
                since = int((self.path.split("since=")[1:] or ["0"])[0] or 0)
                return self._send(200, {"status": host.state(), "map": host.map(),
                                        "chat": [m for m in list(host.chat) if m["seq"] > since],
                                        "voice": voice.available(), "voice_note": voice.why_not()})
            if path == "/api/camera.png":
                if not self._auth():
                    return
                png = host.camera_png()
                return self._send(200, png, "image/png") if png else self._send(404, {"error": "no camera frame (cameras off)"})
            f = (APP / ("index.html" if path in ("/", "") else path.lstrip("/"))).resolve()
            if APP not in f.parents and f != APP / "index.html" or not f.is_file():
                return self._send(404, {"error": "not found"})
            self._send(200, f.read_bytes(), mimetypes.guess_type(f.name)[0] or "application/octet-stream")

        def do_POST(self):
            path = self.path.split("?")[0]
            if not self._auth():
                return
            try:
                body = self._body()
                if path == "/api/estop":                 # first: the fast path never parses or waits on anything else
                    return self._send(200, host.estop())
                if path == "/api/say":
                    text = str(json.loads(body or b"{}").get("text", "")).strip()[:MAX_TEXT]
                    if not text:
                        return self._send(400, {"error": "empty"})
                    return self._send(200, host.say(text))
                if path == "/api/voice":
                    if not voice.available():
                        return self._send(503, {"error": voice.why_not() + "; text chat works"})
                    r = voice.handle_audio(body)
                    return self._send(200, r)
                if path == "/api/tts":
                    if not voice.available():
                        return self._send(503, {"error": voice.why_not()})
                    return self._send(200, voice.speak(str(json.loads(body).get("text", ""))), "audio/wav")
            except Exception as e:                       # noqa: BLE001
                return self._send(500, {"error": f"{type(e).__name__}: {e}"})
            self._send(404, {"error": "not found"})

    return ThreadingHTTPServer((bind, port), H)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--flags", nargs="*", default=[])
    ap.add_argument("--battery", type=float, default=100.0)
    ap.add_argument("--avoid", nargs="*", default=[])
    ap.add_argument("--backend", choices=["numpy", "gazebo"], default="numpy")
    ap.add_argument("--world", default="lab4_air_fetch")
    a = ap.parse_args(argv)
    flags = {f: True for f in a.flags}
    from .host import WebHost
    hflags = {k: v for k, v in flags.items() if k not in ("web_ui", "web_voice")}   # web_gazebo stays: the camera needs it
    if a.backend == "gazebo":                          # flag web_gazebo: the real ROS 2 stack inside the Gazebo container
        if not flags.get("web_gazebo"):
            raise SystemExit("flag web_gazebo is off")
        from gurdy4_flight.ros_robot import RosSession
        sess = RosSession(world=a.world, rigid=False).__enter__()
        host = WebHost(hflags, a.battery, a.avoid, robot="gazebo", make_backend=sess.backend)
    else:
        host = WebHost(hflags, a.battery, a.avoid)
    from .voice import SpeechClient                       # Gurdy 3.0's client (copied); availability is checked per request
    url = os.environ.get("GURDY4_SPEECH_URL", "http://127.0.0.1:8770")
    speech = SpeechClient(url, timeout_s=60.0)
    token = os.environ.get("GURDY4_WEB_TOKEN") or secrets.token_urlsafe(18)
    srv = make_server(host, token, flags, a.port, a.bind, speech, url)
    print(f"open:  http://localhost:{a.port}/#token={token}", flush=True)
    from .speech import Voice
    why = Voice(host, speech, flags, url).why_not()
    print(f"voice: {'on (speech service ' + url + ')' if not why else 'OFF: ' + why + ' (text chat works)'}", flush=True)
    print("stop:  Ctrl+C", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    host.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
