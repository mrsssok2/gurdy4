"""start_web_robot.sh: GUI=1 runs Gazebo with its GUI through WSLg (same options as view_claw_mission.sh), and the
gurdy4_web_robot container is ALWAYS removed: a stale one before the launch (the lock is held by then, so any existing
one is an orphan) and on every exit incl. Ctrl+C (INC-2026-12-05-03: Ctrl+C killed the docker client in the tee pipe and
left the container running Gazebo outside the lock)."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
S = (ROOT / "scripts/start_web_robot.sh").read_text()
M = (ROOT / "scripts/mission_inside.sh").read_text()
L = (ROOT / "scripts/lib_gz_test.sh").read_text()
V = (ROOT / "scripts/view_claw_mission.sh").read_text()


def test_container_removed_before_launch_and_on_every_exit():
    assert S.count("docker rm -f gurdy4_web_robot") >= 2
    trap = next(l for l in S.splitlines() if l.startswith("trap "))
    assert "EXIT" in trap and "INT" in trap and "TERM" in trap
    cleanup = S[S.index("cleanup()"):S.index("trap ")]
    assert "docker rm -f gurdy4_web_robot" in cleanup and "docker rm -f \"$SP\"" in cleanup
    assert S.index("docker rm -f gurdy4_web_robot") < S.index("gz_test_main")


def test_gui_uses_the_viewer_wslg_options():
    for opt in ("/mnt/wslg:/mnt/wslg", "/mnt/wslg/.X11-unix:/tmp/.X11-unix", "/usr/lib/wsl:/usr/lib/wsl:ro", "--device /dev/dxg",
                "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir", "GALLIUM_DRIVER", "QT_QPA_PLATFORM=xcb"):
        assert opt in V and opt in S, opt
    assert "GZ_EXTRA_ARGS" in L and "GZ_GUI" in L
    web = M[M.index('[ "$MISSION" = "web" ] && WORLD=lab4_air_fetch'):]
    assert 'GZ_GUI:-0}" = 1' in web and "gui:=true" in web
    assert "/gui/follow" in M


def test_ctrl_c_removes_the_container_at_once(tmp_path):
    """Stub runner (sleeps like a live website) + stub docker: SIGINT to the script's process group must end it within a
    few seconds and run `docker rm -f gurdy4_web_robot` (bash used to postpone the trap until docker run ended)."""
    import os
    import signal
    import subprocess
    import time
    lib = tmp_path / "lib.sh"
    lib.write_text("gz_test_main() { sleep 60; }\n")
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    (bin_ / "docker").write_text(f"#!/bin/sh\necho \"$@\" >> {tmp_path}/docker.log\nexit 0\n")
    (bin_ / "docker").chmod(0o755)
    env = {**os.environ, "PATH": f"{bin_}:{os.environ['PATH']}", "GZ_LIB": str(lib), "DRY_RUN": "1", "GURDY4_WEB_TOKEN": "t"}
    p = subprocess.Popen(["bash", str(ROOT / "scripts/start_web_robot.sh")], cwd=ROOT, env=env, start_new_session=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(3)
    t0 = time.time()
    os.killpg(p.pid, signal.SIGINT)
    p.wait(timeout=15)
    assert time.time() - t0 < 10
    log = (tmp_path / "docker.log").read_text()
    assert log.count("rm -f gurdy4_web_robot") >= 2                 # before the launch and on the Ctrl+C


def test_server_keeps_web_gazebo_in_the_robot_flags():
    s = (ROOT / "gurdy4_web/server.py").read_text()
    line = next(l for l in s.splitlines() if l.strip().startswith("hflags ="))
    assert '"web_gazebo"' not in line                                # the robot needs it to subscribe to the camera


def test_gui_view_top_is_a_fixed_top_down_camera():
    """GUI_VIEW=top: no follow camera; the GUI camera is placed above the map centre looking straight down, high enough
    for all four rooms (lab4_air x, y in -2..6 m)."""
    web = M[M.index('if [ "${GZ_GUI:-0}" = 1 ]; then'):]
    top = web[web.index('"${GUI_VIEW:-follow}" = top'):]
    assert '/gui/follow' in top and 'data: \\"\\"' in top                          # stop following
    assert "/gui/move_to/pose" in top and "gz.msgs.GUICamera" in top
    assert "x: 2.0" in top and "y: 2.0" in top and "z: 14.0" in top              # above the centre of x, y -2..6
    assert "w: 0.5" in top and "x: -0.5" in top                                   # straight down, +y up on screen
    assert "GUI_VIEW" in L and "GUI_VIEW" in S


def test_top_down_quaternion_looks_down_with_y_up():
    import numpy as np
    w, x, y, z = 0.5, -0.5, 0.5, 0.5
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    assert np.allclose(R @ [1, 0, 0], [0, 0, -1])        # the camera looks along its +x: straight down
    assert np.allclose(R @ [0, 0, 1], [0, 1, 0])         # its up (+z) is the map's +y: north up on screen


def test_walk_crawl_turns_on_the_real_gait():
    """WALK=crawl: flag gentle_crawl for this run (RosRobot then walks with the scripted gentle25 crawl, no teleports);
    default WALK=teleport; anything else is refused."""
    assert 'WALK:-teleport' in S and "gentle_crawl" in S
    blk = S[S.index('case "${WALK:-teleport}" in'):]
    blk = blk[:blk.index("esac")]
    assert "crawl)" in blk and "teleport)" in blk and "exit 2" in blk
    r = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/ros_robot.py").read_text()
    assert 'flags.get("gentle_crawl") and not sess.rigid' in r and "self.teleport_walk = False" in r


def test_walk_crawl_flag_reaches_the_run_flags(tmp_path):
    """Stub runner prints the run flags the start script exports."""
    import os
    import subprocess
    lib = tmp_path / "lib.sh"
    lib.write_text('gz_test_main() { echo "RUNFLAGS=$GURDY4_RUN_FLAGS"; }\n')
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    (bin_ / "docker").write_text("#!/bin/sh\nexit 0\n")
    (bin_ / "docker").chmod(0o755)
    env = {**os.environ, "PATH": f"{bin_}:{os.environ['PATH']}", "GZ_LIB": str(lib), "DRY_RUN": "1", "GURDY4_WEB_TOKEN": "t"}
    out = subprocess.run(["bash", str(ROOT / "scripts/start_web_robot.sh")], cwd=ROOT, env={**env, "WALK": "crawl"},
                         capture_output=True, text=True, timeout=30).stdout
    assert "gentle_crawl" in out.split("RUNFLAGS=")[1].split("\n")[0]
    out = subprocess.run(["bash", str(ROOT / "scripts/start_web_robot.sh")], cwd=ROOT, env=env, capture_output=True,
                         text=True, timeout=30).stdout
    assert "gentle_crawl" not in out.split("RUNFLAGS=")[1].split("\n")[0]
    bad = subprocess.run(["bash", str(ROOT / "scripts/start_web_robot.sh")], cwd=ROOT, env={**env, "WALK": "fly"},
                         capture_output=True, text=True, timeout=30)
    assert bad.returncode == 2
