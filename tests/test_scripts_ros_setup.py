"""No shell script sources a ROS / colcon setup.bash while `set -u` (nounset) is active: those files read unset
variables (AMENT_TRACE_SETUP_FILES ...) and kill the script. Found by the first Gazebo run (2026-11-27)."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = re.compile(r"(^|[;&|]\s*|\s)(source|\.)\s+\S*setup\.(bash|sh)\b")


def nounset_violations(text):
    bad, on = [], False
    for n, line in enumerate(text.splitlines(), 1):
        code = line.split("#", 1)[0]
        for part in re.split(r";", code):
            p = part.strip()
            m = re.match(r"set\s+([-+])([a-zA-Z]+)", p)
            if m and "u" in m.group(2):
                on = m.group(1) == "-"
            elif SOURCE.search(" " + p) and on:
                bad.append((n, line.strip()))
    return bad


def test_checker_catches_the_bug():
    assert nounset_violations("set -euo pipefail\nsource /opt/ros/jazzy/setup.bash\n")
    assert not nounset_violations("set -uo pipefail\nset +u; source /opt/ros/jazzy/setup.bash; set -u\n")


def test_no_script_sources_setup_under_nounset():
    scripts = sorted((ROOT / "scripts").glob("*.sh"))
    assert scripts
    bad = {s.name: v for s in scripts if (v := nounset_violations(s.read_text()))}
    assert not bad, bad
