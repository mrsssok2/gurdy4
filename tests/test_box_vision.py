"""Belly camera + box detector (flag belly_camera), OFFLINE on frames rendered by gurdy4_walk/box_vision_sim.py
(independent 3D ray casting: box sides, claw occlusion, perspective, noise). NOT Gazebo frames: the Gazebo check is
scripts/claw_vision_test.sh (queued under the GPU lock, NOT RUN). Error bounds below are what the offline grid showed
(2026-11-28), with margin; a looser bound would hide a regression."""
import math
import re
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_modes"):
    sys.path.insert(0, str(p))

from gurdy4_flight.ros_robot import standing_heights  # noqa: E402
from gurdy4_walk.box_vision import BoxDetector, VisionTracker  # noqa: E402
from gurdy4_walk.box_vision_sim import render  # noqa: E402

RCFG = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_description/config/robot.yaml").read_text())
VCFG = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/modes.yaml").read_text())["vision"]
H = standing_heights(RCFG)
DET = BoxDetector(RCFG, VCFG)
OFFS = [(dx, dy) for dx in (-0.03, -0.015, 0.0, 0.015, 0.03) for dy in (-0.03, 0.0, 0.03)]


def run(base_z, dx, dy, yaw=0.0, rpy=(0.0, 0.0, 0.0), seed=0, base_xy=(1.2, -0.4), box_rgb_scale=1.0, opening=0.09):
    rng = np.random.default_rng(seed)
    bx, by = base_xy[0] + dx, base_xy[1] + dy
    img = render(RCFG, (base_xy[0], base_xy[1], base_z), rpy, dict(x=bx, y=by, yaw=yaw), opening=opening, rng=rng)
    if box_rgb_scale != 1.0:
        img = img.astype(float)
        red = (img[..., 0] > img[..., 1] * 2) & (img[..., 0] > 60)
        img[red] *= box_rgb_scale
        img = img.clip(0, 255).astype(np.uint8)
    e = DET.estimate(img, (base_xy[0], base_xy[1], base_z), rpy)
    err = None if e is None else math.hypot(e.xy_world[0] - bx, e.xy_world[1] - by)
    return e, err


@pytest.mark.parametrize("pose,bound_mm", [("land", 4.5), ("stand", 8.0)])
def test_on_the_ground_over_the_box(pose, bound_mm):
    rng = np.random.default_rng(1)
    errs = []
    for i, (dx, dy) in enumerate(OFFS):
        e, err = run(H[pose], dx, dy, yaw=rng.uniform(-0.25, 0.25), seed=i)
        assert e is not None, (pose, dx, dy)
        assert e.reliable or dx == -0.03, (pose, dx, dy)   # 3 cm behind the claw: half under the housing, flagged
        errs.append(err)
    assert max(errs) * 1000 <= bound_mm, np.round(np.array(errs) * 1000, 1)


def test_from_the_hover_altitude():
    for i, (dx, dy) in enumerate([(0.0, 0.0), (0.08, -0.05), (-0.1, 0.1), (0.15, 0.0)]):
        e, err = run(H["land"] + 0.6, dx, dy, seed=i)
        assert e is not None and e.reliable and err <= 0.005, (dx, dy, err)


def test_crouch_reliable_estimates_are_good_and_the_hidden_ones_are_flagged():
    flagged = 0
    for i, (dx, dy) in enumerate(OFFS):
        e, err = run(H["crouch"], dx, dy, yaw=0.1, seed=i)
        assert e is not None
        if e.reliable:
            assert err <= 0.020, (dx, dy, err)           # 18 mm seen offline (yawed box): why the tracker keeps the
                                                         # estimate that saw more of the box
        else:
            flagged += 1
    assert flagged >= 3                                   # the box 3 cm behind the claw is mostly under the housing


def test_tracker_does_not_let_a_crouch_view_replace_the_land_view():
    tr = VisionTracker(DET)
    box = dict(x=0.004, y=-0.003, yaw=0.1)
    tr.update(render(RCFG, (0, 0, H["land"]), (0, 0, 0), box), (0, 0, H["land"]), (0, 0, 0), (0, 0), t=1.0)
    good = tr.object_xy()
    for k, dx in enumerate((0.0, 0.004, 0.008)):          # the body drifted during the crouch: the box stays put
        tr.update(render(RCFG, (dx, 0, H["crouch"]), (0, 0, 0), box), (dx, 0, H["crouch"]), (0, 0, 0), (0, 0), t=2.0 + k)
    assert math.hypot(tr.object_xy()[0] - 0.004, tr.object_xy()[1] + 0.003) <= 0.005 and tr.object_xy() == good


def test_robot_tilt_is_compensated():
    for i, rpy in enumerate([(0.05, 0.0, 0.3), (0.0, -0.05, -0.7), (0.04, 0.04, 1.2)]):
        e, err = run(H["land"], 0.01, -0.01, rpy=rpy, seed=i)
        assert e is not None and err <= 0.008, (rpy, err)


def test_darker_box_still_found():
    e, err = run(H["land"], 0.0, 0.0, box_rgb_scale=0.55)
    assert e is not None and err <= 0.006


def test_no_box_and_red_stripe_are_rejected():
    img = render(RCFG, (0, 0, H["land"]), (0, 0, 0), None)
    assert DET.estimate(img, (0, 0, H["land"]), (0, 0, 0)) is None
    img = render(RCFG, (0, 0, H["land"] + 0.4), (0, 0, 0), dict(x=0.12, y=0.05, yaw=0.0, size=(0.2, 0.01, 0.005)))
    assert DET.estimate(img, (0, 0, H["land"] + 0.4), (0, 0, 0)) is None


def test_tracker_keeps_the_last_reliable_estimate_and_seen_needs_a_fresh_frame():
    tr = VisionTracker(DET)
    z = H["land"]
    img = render(RCFG, (0, 0, z), (0, 0, 0), dict(x=0.005, y=0.0, yaw=0.0))
    tr.update(img, (0, 0, z), (0, 0, 0), (0, 0), t=1.0)
    assert tr.object_xy() is not None and abs(tr.object_xy()[0] - 0.005) < 0.004
    hidden = render(RCFG, (0, 0, H["crouch"]), (0, 0, 0), dict(x=-0.03, y=0.03, yaw=0.0))
    e = tr.update(hidden, (0, 0, H["crouch"]), (0, 0, 0), (0, 0), t=1.1)
    assert e is not None and not e.reliable and abs(tr.object_xy()[0] - 0.005) < 0.004    # unreliable ignored
    assert tr.seen(1.2, (0.0, 0.0)) and not tr.seen(5.0, (0.0, 0.0)) and not tr.seen(1.2, (0.1, 0.0))


def test_offline_claw_mission_runs_on_vision_and_grades_on_ground_truth(tmp_path):
    from gurdy4_flight.mission_runs import offline_backend, run_claw
    flags = dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True, belly_camera=True)
    res = run_claw(offline_backend, extra_flags=flags)
    ep = res["episodes"]["claw"]
    assert res["pass"], {k: v for k, v in ep["checks"].items() if not v["ok"]}
    log = [e for _, e in ep["log"]]
    assert "done: locate the object with the belly camera" in log
    v = res["diag"]["vision"]
    assert v["frames"] > 100 and v["reliable"] > 50


def test_ground_truth_only_in_the_grader():
    for f in ("ros2_ws/src/gurdy4_modes/gurdy4_modes/missions.py", "ros2_ws/src/gurdy4_modes/gurdy4_modes/manager.py",
              "ros2_ws/src/gurdy4_walk/gurdy4_walk/claw.py", "ros2_ws/src/gurdy4_walk/gurdy4_walk/box_vision.py"):
        assert "gt_object_xy" not in (ROOT / f).read_text(), f
    rr = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/ros_robot.py").read_text()
    assert "if self.r.vision is not None:" in rr and "return self.vision.object_xy()" in rr
    mr = (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/mission_runs.py").read_text()
    assert 'getattr(r, "gt_object_xy", None)' in mr


def test_description_launch_bridge_and_scripts():
    from gurdy4_core.urdf_model import expand_xacro
    x = expand_xacro(gazebo=True, down_camera=True)
    assert 'sensor name="down_camera"' in x and "front_rgbd" not in x and "<near>0.01</near>" in x
    assert 'sensor name="down_camera"' not in expand_xacro(gazebo=True)          # off by default
    # Gazebo renders cameras only with the Sensors system (ogre2); without it the 2026-11-29 run got 0 frames
    assert x.count("gz-sim-sensors-system") == 1 and "<render_engine>ogre2</render_engine>" in x
    assert "<always_on>true</always_on>" in x
    assert "gz-sim-sensors-system" not in expand_xacro(gazebo=True)              # no render engine without a camera
    launch = (ROOT / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert 'DeclareLaunchArgument("down_camera", default_value="false")' in launch and "bridge_down_camera.yaml" in launch
    br = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_bringup/config/bridge_down_camera.yaml").read_text())
    assert br[0]["ros_topic_name"] == "/gurdy4/down_camera" and br[0]["gz_type_name"] == "gz.msgs.Image"
    assert 'ARGS="$ARGS down_camera:=true"' in (ROOT / "scripts/mission_inside.sh").read_text()
    sh = (ROOT / "scripts/claw_vision_test.sh").read_text()
    assert 'GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre belly_camera"' in sh and "NOT_BEFORE" in sh
    claw = (ROOT / "scripts/claw_mission_test.sh").read_text()        # held-out v2 runs this one: unchanged flags
    # unchanged apart from the optional palm stop (CLAW_PALM_STOP=1): never the camera
    assert re.search(r'GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre(\$\{CLAW_PALM_STOP:\+ claw_palm_stop\})?"\n', claw)
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["belly_camera"] is False


def test_renderer_follows_the_palm_stop_variant():
    """The renderer draws the fingers from robot.yaml (claw.pad, claw.finger_length) of the run's variant: with the palm
    stop (36 mm fingers) the finger pixels end higher; the default render is unchanged in size."""
    from gurdy4_core.robot import apply_variants
    from gurdy4_walk.box_vision_sim import FINGER_RGB
    pv = apply_variants(RCFG, {"claw_palm_stop": True})
    assert pv["claw"]["finger_length"] == 0.036 and RCFG["claw"]["finger_length"] == 0.060
    box = dict(x=0.0, y=0.0, yaw=0.0)
    def finger_px(cfg, h):                                       # the near-black finger pixels (box red, floor grey)
        img = render(cfg, (0.0, 0.0, h), (0, 0, 0), box, opening=0.09, rng=np.random.default_rng(0), noise=0.0)
        return int(np.sum(np.all(img.astype(int) < 255 * FINGER_RGB.max() + 25, axis=-1)))
    assert finger_px(pv, 0.30) < finger_px(RCFG, 0.30)          # shorter fingers: fewer finger pixels from the hover
    assert apply_variants(RCFG, {}) is RCFG                      # off: the same dict, nothing copied or changed
