"""Web UI on the real Gazebo robot (flag web_gazebo, off): the SAME page and WebHost, built on a ROS backend factory
(RosSession.backend) instead of the numpy model. Here a FAKE ROS backend (the numpy robot handed in through the factory,
without the 'offline' marker) stands in for Gazebo: no ROS, no Docker."""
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


def fake_ros_backend(cfg, flags, rcfg, world, start_xy, obj=None):
    from gurdy4_flight.mission_runs import offline_backend
    r = offline_backend(cfg, flags, rcfg, world, start_xy, obj=obj)
    del r.offline                                             # behaves like the Gazebo backend for the host
    r.calls = getattr(r, "calls", 0)
    return r


def gz_host():
    return WebHost(realtime=False, robot="gazebo", make_backend=fake_ros_backend)


def test_flag_off_by_default_and_needed():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["web_gazebo"] is False
    with pytest.raises(RuntimeError, match="web_gazebo"):
        make_server(gz_host(), token="t", flags={"web_ui": True})


def test_fly_to_the_barrel_land_and_estop_in_the_air_on_the_ros_path():
    h = gz_host()
    assert h.state()["backend"] == "gazebo"
    assert "takeoff" in h.say("fly to the blue barrel")["reply"].lower() or "yes" in h.chat[-1]["text"].lower()
    h.say("yes")
    seen_flying = False
    for _ in range(60):                                       # "fly to X" flies there and lands next to it (design)
        h.run(2.0)
        s = h.state()
        seen_flying |= s["flying"]
        if seen_flying and not s["busy"] and s["mode"] == "standing":
            break
    s = h.state()
    assert seen_flying and s["mode"] == "standing" and ((s["x"] - 3.0) ** 2 + (s["y"] - 1.2) ** 2) ** 0.5 < 1.0, s
    assert "ground" in h.say("land")["reply"].lower()             # already landed: answered, nothing moves
    h.say("take off")
    h.run(10.0)
    assert h.state()["z"] > 0.3
    out = h.estop()
    assert "emergency" in out["reply"].lower()
    h.run(15.0)
    assert h.state()["mode"] in ("standing", "stopped")


def test_camera_panel_png_when_frames_exist():
    h = gz_host()
    png = h.camera_png()
    assert png is not None and png[:8] == b"\x89PNG\r\n\x1a\n"
    assert h.state()["camera"] is True


def test_http_camera_endpoint_and_live_pose():
    h = gz_host()
    srv = make_server(h, token="t", flags={"web_ui": True, "web_gazebo": True}, port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        req = urllib.request.Request(base + "/api/camera.png", headers={"X-Token": "t"})
        with urllib.request.urlopen(req, timeout=10) as r:
            assert r.headers.get("Content-Type") == "image/png"
        st = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/api/state", headers={"X-Token": "t"})).read())
        assert st["status"]["backend"] == "gazebo" and "x" in st["status"]
    finally:
        srv.shutdown()


def test_start_script_takes_the_lock_for_the_whole_run():
    s = (ROOT / "scripts/start_web_robot.sh").read_text()
    assert "gurdy4_gpu_lock" in s and "web_gazebo" in s and "voice_gpu" in s
    assert s.index("gurdy4_gpu_lock") < s.index("gz_test_main")
