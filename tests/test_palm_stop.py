"""Claw palm-stop variant (flag claw_palm_stop, default off; INC-2026-11-29-11): 36 mm fingers + a crouch 25.2 mm lower
so the claw housing bottom (the palm) sits 2 mm over the 40 mm box top at the close. Offline only (NOT RUN in Gazebo)."""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_core.checks import palm_stop_checks  # noqa: E402
from gurdy4_core.robot import apply_variants, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel, expand_xacro  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402

RCFG = load_robot()
BOX_H = 0.040


def test_flag_off_by_default_and_the_variant_only_with_it():
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert flags["claw_palm_stop"] is False
    assert load_all()[2]["claw"]["finger_length"] == 0.060
    _, f, r = load_all(claw_palm_stop=True)
    assert f["claw_palm_stop"] and r["claw"]["finger_length"] == 0.036
    assert r["legs"]["poses"]["crouch"] == RCFG["claw"]["palm_stop"]["crouch"] != RCFG["legs"]["poses"]["crouch"]
    assert load_robot()["claw"]["finger_length"] == 0.060                       # the file itself never changes


def test_the_box_height_is_the_one_the_variant_was_built_for():
    """The palm stop is for one object height: the claw scenarios all use the 40 mm box (the world file and every
    scenario block); a different height needs a different crouch."""
    T = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())
    sdf = (ROOT / "ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf").read_text()
    assert "<size>0.05 0.05 0.04</size>" in sdf and RCFG["claw"]["palm_stop"]["object_height_m"] == BOX_H
    blocks = [T["claw_mission"]] + [T[k]["claw_mission"] for k in T if k.startswith("heldout") and "claw_mission" in T[k]]
    assert len(blocks) >= 4 and all(b["object"]["height_m"] == BOX_H for b in blocks if "object" in b)


def test_xacro_finger_length_and_pad_from_robot_yaml():
    import xml.etree.ElementTree as ET
    for arg, L in (({}, 0.060), ({"claw_palm_stop": "true"}, 0.036)):
        root = ET.fromstring(expand_xacro(**arg))
        link = next(l for l in root.iter("link") if l.get("name") == "finger_left")
        size = [float(v) for v in link.find("collision/geometry/box").get("size").split()]
        assert size == pytest.approx([RCFG["claw"]["pad"]["width"], RCFG["claw"]["pad"]["thickness"], L])
    a, b = URDFModel.from_xacro(), URDFModel.from_xacro(claw_palm_stop="true")
    assert a.point("claw_tcp")[2] == pytest.approx(-0.110) and b.point("claw_tcp")[2] == pytest.approx(-0.086)
    assert a.total_mass() == pytest.approx(b.total_mass())                       # finger mass estimate kept (8 g)


def test_palm_stop_description_checks_all_pass():
    checks = palm_stop_checks()
    bad = [c.name for c in checks if not c.ok]
    assert not bad, bad
    v = {c.name: c.value for c in checks}
    assert v["[palm stop] palm over the object top"] == pytest.approx(0.002, abs=2e-4)
    assert v["[palm stop] claw reach to floor (crouch)"] == pytest.approx(0.006, abs=2e-4)


def test_offline_reach_is_geometric():
    """The numpy model now checks the close geometrically: the palm-stop crouch with the 60 mm fingers would drive the
    tips 18 mm into the floor (refused); the default crouch with 36 mm fingers leaves the palm 27 mm over the box."""
    from types import SimpleNamespace
    from gurdy4_flight.numpy_robot import NumpyRobot
    from gurdy4_flight.ros_robot import standing_heights

    def ok(cfg, pose_cfg):
        r = SimpleNamespace(cfg=cfg, MIN_PAD_OVERLAP_M=NumpyRobot.MIN_PAD_OVERLAP_M)
        return NumpyRobot.claw_heights_ok(r, standing_heights(pose_cfg)["crouch"], BOX_H)
    pv = apply_variants(RCFG, {"claw_palm_stop": True})
    assert ok(RCFG, RCFG) and ok(pv, pv)
    assert not ok(RCFG, pv)                                                      # 60 mm fingers in the lower crouch


@pytest.mark.parametrize("palm", (False, True))
def test_offline_claw_mission_passes_with_and_without_the_palm_stop(palm):
    from gurdy4_flight.mission_runs import offline_backend, run_claw
    ex = dict(leg_step_sequence=True, claw_coupled=True, claw_recentre=True)
    if palm:
        ex["claw_palm_stop"] = True
    res = run_claw(offline_backend, extra_flags=ex)
    assert res["pass"], {k: v for k, v in res["episodes"]["claw"]["checks"].items() if not v["ok"]}


def test_scripts_wire_the_flag_to_the_launch():
    claw = (ROOT / "scripts/claw_mission_test.sh").read_text()
    inside = (ROOT / "scripts/mission_inside.sh").read_text()
    launch = (ROOT / "ros2_ws/src/gurdy4_bringup/launch/sim.launch.py").read_text()
    assert "${CLAW_PALM_STOP:+ claw_palm_stop}" in claw
    assert '*" claw_palm_stop "*) ARGS="$ARGS claw_palm_stop:=true"' in inside
    assert 'DeclareLaunchArgument("claw_palm_stop", default_value="false")' in launch and '" claw_palm_stop:=", claw_palm_stop' in launch
