"""Web UI voice (flag web_voice, off): hold-to-talk -> Gurdy 3.0's speech service (Whisper STT) -> the same paths as typed
text; spoken replies via Piper TTS. A stop phrase ALWAYS wins: e-stop first (no LLM, no agent lock), then the text.
Fake speech service here (no audio models)."""
import json
import sys
import threading
import urllib.error
import urllib.request
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_web.host import WebHost  # noqa: E402
from gurdy4_web.server import make_server  # noqa: E402


class FakeSpeech:
    def __init__(self, text, stop=False, rejected=None):
        self.text, self.stop, self.rejected, self.ok, self.seen = text, stop, rejected, True, []

    def available(self):
        return self.ok

    def stt(self, audio, hint=None, places=None):
        self.seen.append(audio)
        return {"text": self.text, "confidence": 0.9, "stop": self.stop, "rejected": self.rejected, "seconds": 0.1}

    def tts(self, text):
        return b"RIFF....WAVEfake:" + text.encode()[:20]


def serve(host, speech, flags=None):
    srv = make_server(host, token="t", flags=flags or {"web_ui": True, "web_voice": True}, port=0, speech=speech)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


def post(url, data, ctype="application/octet-stream"):
    req = urllib.request.Request(url, data=data, headers={"X-Token": "t", "Content-Type": ctype})
    with urllib.request.urlopen(req, timeout=10) as r:
        return r.headers.get("Content-Type"), r.read()


def test_flag_off_by_default():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["web_voice"] is False


def test_voice_command_goes_the_same_path_as_text():
    h = WebHost(realtime=False)
    srv, base = serve(h, FakeSpeech("where is the blue barrel?"))
    try:
        _, b = post(base + "/api/voice", b"\x00" * 2000)
        r = json.loads(b)
        assert r["heard"] == "where is the blue barrel?" and r["reply"]
        roles = [m["role"] for m in h.chat]
        assert roles[-2:] == ["user", "robot"] and h.chat[-2]["voice"] is True
    finally:
        srv.shutdown()


def test_a_stop_phrase_always_wins_even_if_the_service_misses_it():
    h = WebHost(realtime=False)
    h.say("take off to 0.8 m")
    h.say("yes")
    h.run(8.0)
    assert h.state()["z"] > 0.3
    calls = []
    real = h.estop
    h.estop = lambda: (calls.append("estop"), real())[1]
    srv, base = serve(h, FakeSpeech("stop", stop=False))         # our own stop-word check, not the service's flag
    try:
        _, b = post(base + "/api/voice", b"\x00" * 2000)
        r = json.loads(b)
        assert calls == ["estop"] and r["stop"] is True and "emergency" in json.dumps(r).lower()
    finally:
        srv.shutdown()


def test_noise_reaches_nothing():
    h = WebHost(realtime=False)
    n = len(h.chat)
    srv, base = serve(h, FakeSpeech("thanks for watching", rejected="repetition"))
    try:
        _, b = post(base + "/api/voice", b"\x00" * 2000)
        assert json.loads(b)["rejected"] and not any(m["role"] == "user" for m in list(h.chat)[n:])
    finally:
        srv.shutdown()


def test_tts_and_missing_service_say_what_is_missing():
    h = WebHost(realtime=False)
    sp = FakeSpeech("x")
    srv, base = serve(h, sp)
    try:
        ct, b = post(base + "/api/tts", json.dumps({"text": "hello"}).encode(), "application/json")
        assert ct == "audio/wav" and b.startswith(b"RIFF")
        sp.ok = False
        with pytest.raises(urllib.error.HTTPError) as e:
            post(base + "/api/voice", b"\x00" * 10)
        assert e.value.code == 503 and b"8770" in e.value.read()
        st = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/api/state", headers={"X-Token": "t"})).read())
        assert st["voice"] is False and "8770" in st["voice_note"]
    finally:
        srv.shutdown()


def test_voice_needs_its_own_flag():
    h = WebHost(realtime=False)
    srv, base = serve(h, FakeSpeech("x"), flags={"web_ui": True})
    try:
        with pytest.raises(urllib.error.HTTPError) as e:
            post(base + "/api/voice", b"\x00" * 10)
        assert e.value.code == 503 and b"web_voice" in e.value.read()
    finally:
        srv.shutdown()


def test_page_has_hold_to_talk_and_spoken_replies():
    js = (ROOT / "gurdy4_web/app/app.js").read_text()
    assert "pointerdown" in js and "/api/voice" in js and "/api/tts" in js and "speak" in js
