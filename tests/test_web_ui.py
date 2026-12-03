"""Gurdy 4.0 web UI (flag web_ui, off): host on the offline numpy robot + stdlib HTTP API. CPU only, no speech service."""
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


def test_flag_off_by_default_and_server_refuses_without_it():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["web_ui"] is False
    with pytest.raises(RuntimeError, match="web_ui"):
        make_server(WebHost(realtime=False), token="t", flags={})


@pytest.fixture(scope="module")
def host():
    return WebHost(realtime=False)


def test_state_has_status_and_map(host):
    s = host.state()
    for k in ("battery_pct", "mode", "z", "x", "y", "claw", "cap_m", "route", "reported_people"):
        assert k in s
    m = host.map()
    assert set(m["rooms"]) >= {"room A", "room B", "room C", "room D"}
    assert any(o["name"] == "blue_barrel" for o in m["objects"]) and m["people"] and m["landing_spots"]
    assert m["no_fly_radius_m"] == 1.5 and m["cap_m"] > 0


def test_chat_takeoff_flies_and_estop_in_air_is_an_emergency_landing(host):
    r = host.say("take off to 0.8 m")
    assert r["reply"]
    if "yes" in r["reply"].lower() or "?" in r["reply"]:
        host.say("yes")
    host.run(8.0)
    s = host.state()
    assert s["z"] > 0.3 and s["mode"] in ("flying", "takeoff")
    out = host.estop()
    assert "emergency" in out["reply"].lower()
    host.run(10.0)
    assert host.state()["mode"] in ("standing", "stopped", "emergency_land")


def test_route_shows_walk_and_fly_legs():
    h = WebHost(realtime=False)
    h.say("fly to the blue barrel")
    h.say("yes")
    h.run(0.5)
    legs = h.state()["route"]
    assert legs and all(l["mode"] in ("walk", "fly") for l in legs) and any(l["mode"] == "fly" for l in legs)


def _req(url, data=None, token="t", method=None):
    req = urllib.request.Request(url, data=None if data is None else json.dumps(data).encode(), method=method,
                                 headers={"Content-Type": "application/json", "X-Token": token})
    with urllib.request.urlopen(req, timeout=10) as r:
        return json.loads(r.read())


def test_http_api_auth_say_state_estop_and_no_voice():
    h = WebHost(realtime=False)
    srv = make_server(h, token="t", flags={"web_ui": True}, port=0)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        assert _req(base + "/api/health", token="")["ok"]
        with pytest.raises(urllib.error.HTTPError) as e:
            _req(base + "/api/state", token="wrong")
        assert e.value.code == 401
        r = _req(base + "/api/say", {"text": "where is the blue barrel?"})
        assert r["reply"]
        st = _req(base + "/api/state")
        assert st["status"]["battery_pct"] > 0 and st["chat"] and st["map"]["rooms"]
        assert st["voice"] is False                                   # no speech service: text chat still works
        assert _req(base + "/api/estop", {})["reply"]
        with urllib.request.urlopen(base + "/") as r:
            assert b"E-STOP" in r.read()
    finally:
        srv.shutdown()
