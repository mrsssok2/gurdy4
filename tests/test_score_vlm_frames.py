"""scripts/score_vlm_frames.py on fake frames + a scripted model (no Ollama)."""
import importlib.util
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("svf", ROOT / "scripts/score_vlm_frames.py")
svf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(svf)
V = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())["vlm_frames_heldout"]


def frames(tmp, names):
    (tmp / "crops").mkdir()
    for n in names:
        (tmp / "crops" / f"{n}.png").write_bytes(n.encode())
    return tmp


def oracle(png, prompt):
    sp = next(s for s in V["spots"] if s["name"] == png.decode())
    return json.dumps({"anything_there": sp["expect"] == "veto", "what": "x"})


def test_pass_fail_and_not_run(tmp_path):
    names = [s["name"] for s in V["spots"]]
    d = frames(tmp_path, names)
    assert svf.score(d, oracle, {"vlm_prompt_list": True})["status"] == "PASS"
    assert svf.score(d, lambda p, q: '{"anything_there": true, "what": "x"}', {})["status"] == "FAIL"   # false vetoes
    assert svf.score(d, lambda p, q: '{"anything_there": false, "what": "x"}', {})["status"] == "FAIL"  # misses
    assert svf.score(d, lambda p, q: "garbage", {})["status"] == "NOT RUN"


def test_missing_frames_is_not_run(tmp_path):
    d = frames(tmp_path, [s["name"] for s in V["spots"]][:-1])
    assert svf.score(d, oracle, {})["status"] == "NOT RUN"


def test_the_prompt_follows_the_flag(tmp_path):
    d = frames(tmp_path, [s["name"] for s in V["spots"]])
    seen = set()
    svf.score(d, lambda p, q: seen.add(q) or oracle(p, q), {"vlm_prompt_list": True})
    from gurdy4_modes.landing_witness import PROMPT_LIST
    assert seen == {PROMPT_LIST}
