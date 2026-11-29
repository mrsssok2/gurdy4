"""Camera frame / pose timing (INC-2026-11-29-04): replays of the three Gazebo vision dev runs of 2026-11-29.

The camera-guided landings were 12.2 / 32.4 / 19.2 mm off the box (runs 06:28 / 06:58 / 09:05). The Gazebo backend
stamped each belly-camera frame when it ARRIVED and projected it with the pose of the step that processed it, while the
body still moved 0.1-0.3 m/s after "fly to". The replays render each frame from the logged pose at its capture time
(gurdy4_walk/box_vision_sim.py) and run the real detector / tracker:
* the old pairing (pose = capture time + lag) at the fitted lag puts the estimate where each landing came to rest;
* the pose at the capture time (PoseBuffer over the logged odometry) gives <= 5 mm in all three runs;
* the logged Locate windows were never a settled hover: the new Locate gate would not have sampled any of them.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_flight.pose_buffer import PoseBuffer  # noqa: E402
from gurdy4_walk.box_vision import BoxDetector, VisionTracker  # noqa: E402
from gurdy4_walk.box_vision_sim import render  # noqa: E402

RCFG = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml").read_text())
VCFG = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/modes.yaml").read_text())["vision"]
BOX = dict(x=1.5, y=0.0, yaw=0.0)                       # world truth (/box/odom in every run: 1.5000, 0.0000)
# run -> (Locate start s, fitted image / pose lag s, where the landing came to rest x, y (trace))
RUNS = {"20261129_062859": (12.0, 0.05, (1.4864, 0.0009)),
        "20261129_065856": (11.85, 0.10, (1.4684, 0.0086)),
        "20261129_090537": (12.0, 0.05, (1.4811, 0.0025))}


def trace(run):
    rows = list(csv.DictReader(open(ROOT / f"tests/data/vision_run_{run}_locate.csv")))
    t = np.array([float(r["t"]) for r in rows])
    cols = {c: np.array([float(r[c]) for r in rows]) for c in ("x", "y", "base_z", "roll", "pitch", "yaw", "vz")}
    return t, cols


def truth(t, c, tq):
    g = {k: float(np.interp(tq, t, v)) for k, v in c.items()}
    return (g["x"], g["y"], g["base_z"]), (g["roll"], g["pitch"], g["yaw"])


def locate(run, pairing, lag, phase=0.0):
    """Old Locate (n reliable estimates within spread_m, no settle gate) on frames rendered from the trace."""
    t, c = trace(run)
    ts = RUNS[run][0]
    buf = PoseBuffer(horizon_s=10.0)                    # filled up front here (the backend fills it live)
    for k in range(len(t)):                              # the logged odometry (20 Hz) as the backend's pose history
        buf.add(t[k], (c["x"][k], c["y"][k], c["base_z"][k]), (c["roll"][k], c["pitch"][k], c["yaw"][k]))
    tr = VisionTracker(BoxDetector(RCFG, VCFG, (0.05, 0.05, 0.04)))
    rng = np.random.default_rng(0)
    L = VCFG["locate"]
    samples, last = [], None
    tc = 10.5 + phase
    while tc < ts + 2.5:
        xyz, rpy = truth(t, c, tc)
        img = render(RCFG, xyz, rpy, BOX, opening=0.09, rng=rng)
        t_proc = tc + lag
        if pairing == "arrival":                         # the old backend: pose of the processing step
            pose = truth(t, c, t_proc)
        else:                                            # the fix: the pose at the capture time
            pose = buf.at(tc)
        tr.update(img, pose[0], pose[1], (0.0, 0.0), tc if pairing == "capture" else t_proc)
        if t_proc >= ts:
            e = tr.best
            if e is not None and e.t != last:
                last = e.t
                samples.append(e.xy_world)
                if len(samples) >= L["n"]:
                    P = np.asarray(samples[-L["n"]:])
                    m = P.mean(0)
                    if np.max(np.hypot(*(P - m).T)) <= L["spread_m"]:
                        return t_proc, (float(m[0]), float(m[1]))
        tc += 1.0 / RCFG["sensors"]["down_camera"]["rate_hz"]
    raise AssertionError("not located")


@pytest.mark.parametrize("run", sorted(RUNS))
def test_old_pairing_at_the_fitted_lag_reproduces_where_the_landing_ended(run):
    ts, lag, rest = RUNS[run]
    _, xy = locate(run, "arrival", lag)
    assert abs(xy[0] - rest[0]) < 0.006, (xy, rest)     # x: the axis the body moved in during Locate
    assert math.hypot(xy[0] - BOX["x"], xy[1] - BOX["y"]) > 0.012   # the estimate itself was the error


@pytest.mark.parametrize("run", sorted(RUNS))
@pytest.mark.parametrize("phase", (0.0, 0.05))
def test_pose_at_capture_time_puts_the_estimate_on_the_box(run, phase):
    _, xy = locate(run, "capture", RUNS[run][1], phase)
    assert math.hypot(xy[0] - BOX["x"], xy[1] - BOX["y"]) < 0.005, xy


@pytest.mark.parametrize("run", sorted(RUNS))
def test_the_logged_locate_windows_were_not_a_settled_hover(run):
    """Locate ran 0.4-0.45 s right after "fly to" ended; the new gate (ground speed and |vz| <= settle_speed_mps,
    tilt <= settle_tilt_deg) would not have counted a single frame of it."""
    t, c = trace(run)
    ts = RUNS[run][0]
    vx, vy = np.gradient(c["x"], t), np.gradient(c["y"], t)
    L = VCFG["locate"]
    w = (t >= ts) & (t <= ts + 0.45)
    settled = ((np.hypot(vx, vy) <= L["settle_speed_mps"]) & (np.abs(c["vz"]) <= L["settle_speed_mps"])
               & (np.abs(c["roll"]) <= math.radians(L["settle_tilt_deg"]))
               & (np.abs(c["pitch"]) <= math.radians(L["settle_tilt_deg"])))
    assert w.sum() >= 8 and not settled[w].any()


# ------------------------------------------------------------------ PoseBuffer
def test_pose_buffer_interpolates_and_wraps_yaw():
    b = PoseBuffer()
    b.add(0.0, (0, 0, 0), (0, 0, math.pi - 0.1))
    b.add(0.1, (1, 2, 3), (0.2, 0, -math.pi + 0.1))
    p, r = b.at(0.05)
    assert p == pytest.approx((0.5, 1.0, 1.5)) and r[0] == pytest.approx(0.1)
    assert abs(abs(r[2]) - math.pi) < 1e-9                        # through +-pi, not through 0


def test_pose_buffer_out_of_range_and_tolerance():
    b = PoseBuffer(horizon_s=1.0, tol_s=0.02)
    assert b.at(0.0) is None
    for k in range(30):
        b.add(0.1 * k, (k, 0, 0), (0, 0, 0))
    assert b.at(1.0) is None                                      # older than the 1 s horizon: never a guess
    assert b.at(2.9 + 0.01)[0][0] == 29                           # a stamp just newer than the last pose
    assert b.at(2.9 + 0.05) is None
    b.add(0.5, (7, 0, 0), (0, 0, 0))                              # time went backwards (world reset): start over
    assert len(b) == 1 and b.at(0.5)[0][0] == 7


# ------------------------------------------------------------------ the settled-hover gate in the Locate step
def test_locate_samples_only_frames_captured_in_a_settled_hover():
    from types import SimpleNamespace
    from gurdy4_modes.missions import Ctx, Locate
    from gurdy4_walk.box_vision import BoxEstimate
    from gurdy4_modes.state import Result
    st = SimpleNamespace(ground_speed=0.2, vz=0.0, roll=0.0, pitch=0.0, z=0.6, armed=True, feet_contact=0)
    tr = VisionTracker(BoxDetector(RCFG, VCFG, (0.05, 0.05, 0.04)))
    robot = SimpleNamespace(vision=tr, state=lambda: st)
    mm = SimpleNamespace(robot=robot, cfg={"vision": VCFG}, world=SimpleNamespace(obstacle=lambda n: None),
                         mode="flying", events=[], hold_position=lambda: Result(True))
    c = Ctx(mm=mm)
    step = Locate()
    step.start(c)

    def frame(t, xy):
        tr.last_t = t
        tr.last_reliable = BoxEstimate(xy, (0.0, 0.0), 0.0, 400, (False, False), True, t, 1.0)
    for k in range(10):                                           # moving: every frame is ignored
        frame(1.0 + 0.1 * k, (1.47, 0.0))
        assert not step.done(c)
    assert step.samples == []
    st.ground_speed = 0.01                                        # settled from here on
    assert not step.done(c)                                       # the frame captured before settling is not used
    assert step.samples == []
    ok = False
    for k in range(5):
        frame(2.1 + 0.1 * k, (1.5 + 0.001 * k, 0.0))
        ok = step.done(c)
    assert ok and c.located[0] == pytest.approx(1.502, abs=1e-6) and tr.located == c.located
    step.start(c)                                                 # a tilt alone also blocks sampling
    st.pitch = math.radians(5.0)
    frame(3.0, (1.5, 0.0))
    assert not step.done(c) and step.samples == []
    st.pitch = 0.0                                                # one unsettled moment keeps the samples taken
    for k in range(3):
        frame(3.1 + 0.1 * k, (1.5, 0.0))
        step.done(c)
    st.ground_speed = 0.2
    frame(3.4, (1.47, 0.0))
    step.done(c)
    st.ground_speed = 0.01
    step.done(c)                                                  # 3.4 was captured before settling again: skipped
    assert len(step.samples) == 3 and all(p == (1.5, 0.0) for p in step.samples)


def test_offline_claw_mission_with_100_ms_camera_lag_locates_on_the_box():
    """End to end on the numpy model: frames arrive 100 ms after capture and are projected with the PoseBuffer pose at
    their capture time (the Gazebo backend's path); Locate samples only a settled hover; the mission passes on vision.
    (The numpy model's "fly to" ends nearly settled, so its old-pairing error is only ~6 mm: the Gazebo traces above
    are the evidence for the size of the effect.)"""
    from gurdy4_flight.mission_runs import offline_backend, run_claw

    def backend(*a, **k):
        r = offline_backend(*a, **k)
        r.cam_lag_s, r.cam_pairing = 0.1, "capture"
        return r
    res = run_claw(backend, extra_flags=dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True,
                                             belly_camera=True))
    ep = res["episodes"]["claw"]
    assert res["pass"], {k: v for k, v in ep["checks"].items() if not v["ok"]}
    v = res["diag"]["vision"]
    # < 5 mm = the detector's offline accuracy (docs/belly_camera.md); was 3 mm, 3.09 mm after the plugin velocity clamp
    # entered the offline model (2.56 mm with no camera lag at all: detector error, not timing)
    assert math.hypot(v["located"][0] - 1.5, v["located"][1]) < 0.005, v["located"]
    assert v["skipped"] == 0 and v["lag_ms"]["p50"] == pytest.approx(100.0, abs=5.0)
