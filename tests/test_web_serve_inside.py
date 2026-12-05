"""INC-2026-12-05-02: inside the Gazebo container the website crashed at start (`No module named 'rclpy'`: the server
command REPLACED PYTHONPATH, dropping ROS's) and the run still printed "exit code 0: PASS". scripts/web_serve_inside.sh
now prepends to PYTHONPATH, waits for /api/health, and exits non-zero with a clear message when the server dies or never
answers; a stop by signal is a clean exit. Stub servers here (no ROS)."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
S = ROOT / "scripts/web_serve_inside.sh"


def run(cmd, timeout=40, up=6, **kw):
    env = {**os.environ, "WEB_SERVER_CMD": cmd, "WEB_UP_TIMEOUT": str(up), "WEB_PORT": "18093", "OUT": "/tmp", **kw}
    return subprocess.Popen(["bash", str(S)], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)


def test_prepends_pythonpath_never_replaces():
    s = S.read_text()
    assert 'PYTHONPATH="ros2_ws/src/gurdy4_flight:ros2_ws/src/gurdy4_walk:ros2_ws/src/gurdy4_modes:.${PYTHONPATH:+:$PYTHONPATH}"' in s
    m = (ROOT / "scripts/mission_inside.sh").read_text()
    assert "scripts/web_serve_inside.sh" in m and "PYTHONPATH=ros2_ws/src/gurdy4_flight:ros2_ws/src/gurdy4_walk:ros2_ws/src/gurdy4_modes:. python3" not in m


def test_a_server_that_dies_fails_loudly():
    p = run("python3 -c 'import sys; sys.exit(\"ModuleNotFoundError: No module named rclpy\")'")
    out, _ = p.communicate(timeout=40)
    assert p.returncode == 2 and "WEB SERVER DIED" in out and "rclpy" in out


def test_a_server_that_never_answers_fails_loudly():
    p = run("sleep 60", up=4)
    out, _ = p.communicate(timeout=40)
    assert p.returncode == 2 and "NEVER ANSWERED" in out


def test_a_healthy_server_stopped_by_a_signal_is_clean():
    stub = ("python3 -c \"import http.server as h\nclass H(h.BaseHTTPRequestHandler):\n def do_GET(s):\n  s.send_response(200);"
            "s.end_headers();s.wfile.write(b'{}')\n def log_message(s,*a): pass\nh.HTTPServer(('127.0.0.1',18093),H).serve_forever()\"")
    p = run(stub, up=10)
    t0 = time.time()
    line = ""
    while time.time() - t0 < 15 and "WEB UP" not in line:
        line += p.stdout.readline()
    assert "WEB UP" in line
    os.killpg(p.pid, signal.SIGTERM)
    out, _ = p.communicate(timeout=20)
    assert p.returncode == 0 and "stopped" in out.lower()


def test_start_script_fails_loudly_on_a_non_zero_run():
    s = (ROOT / "scripts/start_web_robot.sh").read_text()
    assert "WEBSITE FAILED" in s and 'exit "$RC"' in s
