"""INC-2026-12-01-02: the first lab4_air Gazebo launch died ('Unable to find or download file', gz exit 255): the launch got
a bare 'lab4_air.sdf' that is not on GZ_SIM_RESOURCE_PATH. Our worlds are now passed by their installed path; every world
mission_inside.sh accepts exists, is installed, and its <world name> equals the file name (the set_pose service uses it)."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INSIDE = (ROOT / "scripts/mission_inside.sh").read_text()
WORLDS = ROOT / "ros2_ws/src/gurdy4_bringup/worlds"


def test_our_worlds_go_by_installed_path():
    assert "world:=$WFILE" in INSIDE and "world:=$WORLD.sdf" not in INSIDE
    assert 'share/gurdy4_bringup/worlds/$WORLD.sdf' in INSIDE
    assert "install(DIRECTORY launch config worlds" in (ROOT / "ros2_ws/src/gurdy4_bringup/CMakeLists.txt").read_text()


def test_every_accepted_world_exists_with_its_own_name():
    names = re.search(r'case "\$WORLD" in ([\w|]+)\)', INSIDE).group(1).split("|")
    assert "lab4_air" in names
    for n in names:
        if n == "empty":
            continue
        sdf = (WORLDS / f"{n}.sdf").read_text()
        assert f'<world name="{n}">' in sdf
