"""B1: Gurdy 3.0's agent is vendored UNCHANGED (third_party/gurdy3_brain, pinned commit, sha256 per file) and runs here
as Gurdy 3.0 evaluates it (its mock world + KeywordLLM). The router sits in front of it (decision 2026-12-01)."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_modes"))
sys.path.insert(0, str(ROOT))


def test_vendored_files_are_byte_identical_to_the_pin():
    r = subprocess.run(["bash", "scripts/vendor_gurdy3_brain.sh", "--check"], cwd=ROOT, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_every_vendored_file_is_listed_and_nothing_else_is_there():
    import re
    d = ROOT / "third_party/gurdy3_brain"
    listed = {m.group(1) for m in re.finditer(r"^\s+(\S+): [0-9a-f]{64}$", (d / "VENDOR.yaml").read_text(), re.M)}
    present = {str(p.relative_to(d)) for p in d.rglob("*") if p.is_file() and "__pycache__" not in p.parts
               and p.name != "VENDOR.yaml"}
    assert present == listed


def test_the_agent_is_unchanged_24_tools_and_refuses_flight():
    from gurdy4_modes.brain.g3 import make_g3_agent
    from brain.tools.specs import TOOLS                                 # Gurdy 3.0's own table (vendored)
    assert len(TOOLS) == 24 and not {"takeoff", "fly_to", "land", "fetch"} & set(TOOLS)
    a = make_g3_agent()
    assert "home" in a.say("where am i").reply.lower()
    r = a.say("take off and fly to room A")
    assert not r.calls                                                  # it never flies: the router keeps flight away
    assert not a.errors


def test_only_g3_py_puts_it_on_the_path():
    hits = [p for p in (ROOT / "ros2_ws/src").rglob("*.py") if "gurdy3_brain" in p.read_text() and p.name != "g3.py"]
    assert not [h for h in hits if "/test/" not in str(h)], hits
