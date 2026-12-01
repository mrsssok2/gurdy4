"""VARIANT world lab4_air_fetch = lab4_air + one 5 cm floor box the body can land over (VLN fetch target for the Gazebo
run of 2026-11-29). The base world and the worlds of the queued walk / vision checks and held-out claw v2 are unchanged."""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ROOT = Path(__file__).resolve().parents[4]

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.state import RobotState  # noqa: E402
from gurdy4_modes.vln import VLN4Planner  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402

BASE = json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())
FETCH = json.loads((ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json").read_text())
CLAW = dict(vln=True, flight_enabled=True, auto_mode_choice=True, claw_controller=True, carry_in_flight=True, straddle_grasp=True)


def test_variant_is_the_base_plus_one_box():
    extra = [o for o in FETCH["objects"] if o not in BASE["objects"]]
    assert [o["name"] for o in extra] == ["box_fetch"] and len(FETCH["objects"]) == len(BASE["objects"]) + 1
    assert {k: v for k, v in FETCH.items() if k not in ("objects", "world")} == {k: v for k, v in BASE.items() if k not in ("objects", "world")}
    b = extra[0]
    cfg, _, rcfg = load_all()
    assert b["top"] - b["z0"] <= cfg["straddle"]["max_object_height_m"] and b["mass"] <= rcfg["payload"]["limit_kg"]
    assert b["pickable"] and b["on"] == "floor"


def test_variant_sdf():
    root = ET.parse(ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air_fetch.sdf").getroot()
    w = root.find("world")
    assert w.get("name") == "lab4_air_fetch"                     # RosSession(world=...) set_pose service name
    box = [m for m in w.findall("model") if m.get("name") == "box_fetch"]
    assert len(box) == 1 and box[0].find("plugin/odom_topic").text == "/box/odom"   # ground truth for grading only
    base = ET.parse(ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air.sdf").getroot().find("world")
    assert base.get("name") == "lab4_air" and not [m for m in base.findall("model") if m.get("name") == "box_fetch"]


def test_fetch_plan_on_the_variant_and_not_on_the_base():
    cfg, f, rcfg = load_all(**CLAW)
    p = VLN4Planner(World3D(FETCH, cfg, speeds=rcfg["speeds"]), cfg, f, rcfg).plan("pick up the green box", RobotState())
    assert p.ok and p.fetch["name"] == "box_fetch" and p.fetch["mass_kg"] == 0.08, p.reply
    q = VLN4Planner(World3D(BASE, cfg, speeds=rcfg["speeds"]), cfg, f, rcfg).plan("pick up the green box", RobotState())
    assert q.code == "LANDMARK_NOT_FOUND"


def test_queued_runs_keep_their_worlds():
    inside = (ROOT / "scripts/mission_inside.sh").read_text()
    assert "WORLD=empty\n" in inside                                       # walk / claw / vision: empty.sdf
    assert '[ "$MISSION" = "vln" ] && WORLD="${VLN_WORLD:-lab4_air}"' in inside   # VLN: lab4_air unless VLN_WORLD=empty
    for sh in ("walk_check_test.sh", "claw_vision_test.sh", "claw_mission_test.sh", "heldout_claw_v2.sh"):
        assert "lab4_air" not in (ROOT / "scripts" / sh).read_text(), sh
