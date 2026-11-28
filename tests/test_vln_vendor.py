"""The Gurdy 3.0 VLN library is reused as a vendored copy pinned to one commit, never edited (in gurdy3 or here)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
VEND = ROOT / "third_party/gurdy3_vln"
G3 = Path.home() / "projects/gurdy3-vln"


def test_vendored_files_match_the_pin():
    r = subprocess.run(["bash", str(ROOT / "scripts/vendor_gurdy3_vln.sh"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_pin_and_file_list():
    v = yaml.safe_load((VEND / "VENDOR.yaml").read_text())
    assert re.fullmatch(r"[0-9a-f]{40}", v["commit"])
    assert v["commit"] in (ROOT / "scripts/vendor_gurdy3_vln.sh").read_text()
    assert set(v["sha256"]) == {p.name for p in VEND.iterdir() if p.is_file() and p.name != "VENDOR.yaml"}


@pytest.mark.skipif(not (G3 / ".git").exists(), reason="no local Gurdy 3.0 VLN clone")
def test_vendored_files_are_byte_identical_to_gurdy3_at_the_pin():
    v = yaml.safe_load((VEND / "VENDOR.yaml").read_text())
    for name in v["sha256"]:
        src = subprocess.run(["git", "-C", str(G3), "show", f"{v['commit']}:brain/vln/{name}"], capture_output=True, check=True).stdout
        assert src == (VEND / name).read_bytes(), name


def test_gurdy4_never_patches_the_library():
    """Extensions live in gurdy4_modes/vln.py and never assign into the vendored modules (no monkeypatching)."""
    src = (ROOT / "ros2_ws/src/gurdy4_modes/gurdy4_modes/vln.py").read_text()
    assert not re.search(r"\bg3(plan|kw)\.\w+\s*(=|\.update\(|\.append\(|\[)", src)
    assert "setattr(g3" not in src


def test_vendored_keyword_never_shadows_the_stdlib():
    code = ("import sys; sys.path.insert(0, %r); import gurdy4_modes.vln, keyword; "
            "assert keyword.iskeyword('def'), keyword.__file__" % str(ROOT / "ros2_ws/src/gurdy4_modes"))
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
