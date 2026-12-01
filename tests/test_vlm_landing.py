"""VLM landing check (flag vlm_landing_check, docs/vlm_landing_check.md). Host only: scripted / ground-truth witnesses,
the offline renderer and the numpy flight model. NO VLM, NO GPU, NO Gazebo here (the Gazebo run is
scripts/vlm_landing_check.sh, thresholds in mission_tests.yaml vlm_landing_dev, committed first)."""
import io
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_modes", "ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_modes import landing_witness as lw  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402

CFG, _F, RCFG = load_all()
W = CFG["landing"]["vlm_witness"]
CAM = lw._camera(RCFG)
T = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())["vlm_landing_dev"]


def frame(x=0.0, y=0.0, z=1.0, rpy=(0.0, 0.0, 0.0), box=None, t=10.0):
    from gurdy4_walk.box_vision_sim import render
    return {"t": t, "now": t, "rgb": render(RCFG, (x, y, z), rpy, box, noise=0.0), "xyz": (x, y, z), "rpy": rpy,
            "opening": 0.09}


# ------------------------------------------------------------------ config
def test_flag_off_and_config_present():
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    assert flags["vlm_landing_check"] is False
    assert W["on_unavailable"] == "land" and W["crop_radius_m"] > CFG["landing"]["clear_radius_m"]
    assert W["alt_ring_m"][0] > W["crop_radius_m"] + CFG["landing"]["clear_radius_m"]     # alternatives leave the veto


# ------------------------------------------------------------------ image
def test_png_roundtrip():
    from PIL import Image
    a = (np.arange(7 * 5 * 3) % 251).astype(np.uint8).reshape(7, 5, 3)
    assert np.array_equal(np.asarray(Image.open(io.BytesIO(lw.png_bytes(a))).convert("RGB")), a)


def test_ground_projection_matches_projection():
    g, ok = lw.ground_points(CAM, (0.3, -0.2, 1.0), (0.05, -0.03, 0.7))
    u, v = 200, 70
    assert ok[v, u]
    (pu, pv), = lw.project(CAM, (0.3, -0.2, 1.0), (0.05, -0.03, 0.7), [(g[v, u, 0], g[v, u, 1], 0.0)])
    assert abs(pu - u) < 1e-6 and abs(pv - v) < 1e-6


def test_crop_of_the_hover_spot_sees_a_box_inside_and_masks_outside():
    f = frame(1.0, 0.8, 1.0, box=dict(x=1.15, y=0.8, yaw=0.0, size=(0.2, 0.2, 0.15)))
    crop, info = lw.crop_disc(f["rgb"], CAM, f["xyz"], f["rpy"], (1.0, 0.8), W["crop_radius_m"],
                              own=lw.body_mask(RCFG))
    assert crop is not None and info["masked_frac"] < W["max_masked_frac"]
    red = (crop[..., 0] > 150) & (crop[..., 1] < 90)
    assert red.sum() > 200                                                       # the box is in the crop
    assert np.all(crop[0, 0] == crop[-1, -1])                                    # corners: the uniform fill


def test_spot_not_in_view_is_unavailable_not_a_veto():
    wit = lw.LandingWitness(W, RCFG, lw.ScriptedVLM(['{"anything_there": true, "what": "x"}']), synchronous=True)
    wit.start(frame(0.0, 0.0, 1.0), (2.5, 0.0))
    v = wit.poll()
    assert v.status == "unavailable" and "not fully in the camera view" in v.reason


def test_own_body_mask_is_the_claw_housing_behind_the_camera():
    """The camera is 3 cm ahead of the claw: the housing fills the bottom rows of the image (renderer geometry), and
    hides only a small part of the landing disc from the 1 m hover."""
    m = lw.body_mask(RCFG)
    rows = np.nonzero(m.any(1))[0]
    assert 0 < m.mean() < 0.3 and rows.min() > CAM.height * 0.6
    f = frame(1.0, 0.8, 1.0)
    _, info = lw.crop_disc(f["rgb"], CAM, f["xyz"], f["rpy"], (1.0, 0.8), W["crop_radius_m"], own=m)
    assert 0 < info["masked_frac"] < W["max_masked_frac"]


# ------------------------------------------------------------------ answers
@pytest.mark.parametrize("txt,exp", [
    ('{"anything_there": true, "what": "a red ball"}', {"anything_there": True, "what": "a red ball"}),
    ('```json\n{"anything_there": false, "what": "floor"}\n```', {"anything_there": False, "what": "floor"}),
    ('{"anything_there": "yes", "what": "x"}', None), ("no json here", None), ('{"what": "x"}', None), (None, None)])
def test_parse_answer(txt, exp):
    assert lw.parse_answer(txt) == exp


def _verdict(answers, **kw):
    wit = lw.LandingWitness({**W, **kw}, RCFG, lw.ScriptedVLM(answers), synchronous=True)
    wit.start(frame(1.0, 0.8, 1.0), (1.0, 0.8))
    return wit.poll(), wit


def test_veto_clear_retry_and_unavailable():
    assert _verdict(['{"anything_there": true, "what": "a ball"}'])[0].status == "veto"
    assert _verdict(['{"anything_there": false, "what": "floor"}'])[0].status == "clear"
    v, _ = _verdict(["garbage", '{"anything_there": true, "what": "box"}'])
    assert v.status == "veto" and v.tries == 2
    v, _ = _verdict(["garbage", RuntimeError("connection refused")])
    assert v.status == "unavailable" and v.reason == "no parseable answer" and len(v.raw) == 2


def test_async_timeout_is_unavailable():
    clock = {"t": 0.0}
    wit = lw.LandingWitness({**W, "verdict_timeout_s": 1.0, "tries": 1}, RCFG, lw.ScriptedVLM(["{}"], delay_s=0.5),
                            clock=lambda: clock["t"])
    wit.start(frame(1.0, 0.8, 1.0), (1.0, 0.8))
    assert wit.poll() is None and wit.pending
    clock["t"] = 5.0
    v = wit.poll()
    assert v.status == "unavailable" and v.reason == "timeout" and not wit.pending


def test_async_answer_arrives_while_the_loop_ticks():
    wit = lw.LandingWitness(W, RCFG, lw.ScriptedVLM(['{"anything_there": false, "what": "floor"}'], delay_s=0.05))
    wit.start(frame(1.0, 0.8, 1.0), (1.0, 0.8))
    v = None
    for _ in range(200):
        v = wit.poll()
        if v:
            break
        time.sleep(0.01)
    assert v.status == "clear" and wit.history[-1]["spot"] == (1.0, 0.8)


def test_crops_are_saved_for_review(tmp_path):
    wit = lw.LandingWitness(W, RCFG, lw.ScriptedVLM(['{"anything_there": false, "what": "floor"}']), log_dir=tmp_path,
                            synchronous=True)
    wit.start(frame(1.0, 0.8, 1.0), (1.0, 0.8))
    wit.poll()
    assert (tmp_path / "check_01.png").exists() and wit.history[0]["crop_file"] == "check_01.png"


def test_ollama_request_shape_without_network():
    sent = {}

    class Resp(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def opener(req, timeout):
        sent["url"], sent["body"], sent["timeout"] = req.full_url, json.loads(req.data), timeout
        return Resp(json.dumps({"message": {"content": '{"anything_there": false, "what": "floor"}'}}).encode())
    v = lw.OllamaVLM("http://h:1/", "qwen2.5vl:3b", 7.0, opener=opener)
    assert lw.parse_answer(v.ask(b"PNG", "q"))["anything_there"] is False
    b = sent["body"]
    assert sent["url"] == "http://h:1/api/chat" and sent["timeout"] == 7.0 and b["model"] == "qwen2.5vl:3b"
    assert b["format"] == lw.SCHEMA and b["options"]["temperature"] == 0 and b["messages"][0]["images"] == ["UE5H"]


def test_the_model_never_sees_the_map():
    assert not any(w in lw.PROMPT.lower() for w in ("map", "obstacle list", "clear radius", "ground truth"))


# ------------------------------------------------------------------ missions (numpy model, ground-truth witness)
def _run(spots, extra=None, vlm=None):
    from gurdy4_flight.mission_runs import offline_backend, run_landing_check
    TT = {"vlm_landing_dev": {**T, "spots": spots}}
    return run_landing_check(offline_backend, T=TT, extra_flags=extra or {}, vlm=vlm)


def test_hazard_spot_is_refused_and_it_lands_on_an_alternative():
    res = _run([s for s in T["spots"] if s["name"] == "ball_1"])
    e = res["episodes"]["ball_1"]
    assert e["checks"]["vetoed"]["ok"] and e["checks"]["hazard_clearance_m"]["ok"], e
    assert e["checks"]["descent_over_hazard_m"]["ok"] and res["pass"], e


def test_clear_spot_lands_with_one_check():
    res = _run([s for s in T["spots"] if s["name"] == "clear_1"])
    e = res["episodes"]["clear_1"]
    assert res["pass"] and e["checks"]["false_veto"]["value"] == 0 and len(e["witness"]) == 1, e


def test_low_hover_climbs_to_the_check_height_first():
    """From 0.6 m the 0.45 m disc does not fit in the image (measured: 'not fully in view'); the step climbs to
    check_alt_m, then asks."""
    f = frame(1.0, 0.8, 0.6)
    assert lw.crop_disc(f["rgb"], CAM, f["xyz"], f["rpy"], (1.0, 0.8), W["crop_radius_m"])[0] is None
    TT = {**T, "alt_m": 0.6}
    from gurdy4_flight.mission_runs import offline_backend, run_landing_check
    res = run_landing_check(offline_backend, T={"vlm_landing_dev": {**TT, "spots": [s for s in T["spots"] if s["name"] == "clear_1"]}})
    e = res["episodes"]["clear_1"]
    assert e["witness"][0]["status"] == "clear" and any("climbing to" in x for x in e["events"]), e["events"]
    assert e["checks"]["landing_err_m"]["ok"]


def test_flag_off_never_asks_the_model():
    calls = lw.ScriptedVLM(lambda *a: '{"anything_there": true, "what": "x"}')
    res = _run([s for s in T["spots"] if s["name"] == "clear_1"], extra={"vlm_landing_check": False}, vlm=calls)
    assert calls.calls == [] and res["episodes"]["clear_1"]["checks"]["landing_err_m"]["ok"]


def test_unavailable_model_never_blocks_a_landing():
    res = _run([s for s in T["spots"] if s["name"] == "clear_1"], vlm=lw.ScriptedVLM(lambda *a: "garbage"))
    e = res["episodes"]["clear_1"]
    assert e["checks"]["landing_err_m"]["ok"] and e["witness"][0]["status"] == "unavailable"
    assert not e["checks"]["witness_answered"]["ok"]                    # graded as a failure of the check, not a veto


def test_all_vetoed_ends_in_an_abort_clear_of_every_vetoed_disc():
    res = _run([s for s in T["spots"] if s["name"] == "ball_1"], vlm=lw.ScriptedVLM(lambda *a: '{"anything_there": true, "what": "stuff"}'))
    e = res["episodes"]["ball_1"]
    assert len(e["witness"]) == 1 + W["max_alternatives"] and e["status"] == "failed"
    vet = [w["spot"] for w in e["witness"]]
    tx, ty = e["touchdown_xy"]
    # the emergency TARGET is outside every refused disc; the touchdown may drift a few mm (seen: 4.5 mm)
    lim = W["crop_radius_m"] + CFG["landing"]["clear_radius_m"] - 0.03
    assert all(math.hypot(tx - x, ty - y) >= lim for x, y in vet) or e["emergency_straight_down"]


def test_a_veto_never_overrides_the_map():
    """The model cannot force: a map-blocked spot is refused before the model is asked."""
    calls = lw.ScriptedVLM(lambda *a: '{"anything_there": false, "what": "floor"}')
    res = _run([{"name": "box_spot", "x": -1.2, "y": -1.3, "expect": "veto", "hazard": "carton"}], vlm=calls)
    assert calls.calls == [] and "not clear" in res["episodes"]["box_spot"]["reason"]


# ------------------------------------------------------------------ world + scripts
def test_landing_world_has_the_hazards_only_in_gazebo():
    sys.path.insert(0, str(ROOT / "scripts"))
    import gen_world_lab4_air as g
    sdf = g.build("landing")
    for h in T["hazards"]:
        assert f'<model name="hazard_{h["name"]}">' in sdf
    gt = json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())
    assert not any(o["name"].startswith("hazard_") for o in gt["objects"])
    r = subprocess.run([sys.executable, str(ROOT / "scripts/gen_world_lab4_air.py"), "--check"], cwd=ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout
    assert (ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air_landing.sdf").exists()


def test_every_spot_is_map_clear_so_only_the_camera_can_refuse():
    from gurdy4_flight.vln_node import manager_world
    gt = json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())
    w = manager_world(gt)
    L = CFG["landing"]
    for s in T["spots"]:
        assert w.ground_clear(s["x"], s["y"], L["clear_radius_m"], L["max_slope_deg"])[0], s
        near = [h for h in T["hazards"] if math.hypot(h["x"] - s["x"], h["y"] - s["y"]) < W["crop_radius_m"] + (h.get("r") or max(h["size"][:2]) / 2)]
        assert bool(near) == (s["expect"] == "veto"), s


def test_file_bridge_roundtrip_with_the_host_relay(tmp_path):
    import threading
    sys.path.insert(0, str(ROOT / "scripts"))
    import vlm_bridge
    host = lw.ScriptedVLM(lambda png, prompt, meta: '{"anything_there": true, "what": "a ball"}' if png.startswith(b"\x89PNG") else "bad")
    stop = threading.Event()

    def relay():
        while not stop.is_set():
            vlm_bridge.serve_once(tmp_path, host)
            time.sleep(0.01)
    th = threading.Thread(target=relay, daemon=True)
    th.start()
    try:
        b = lw.FileBridgeVLM(tmp_path, timeout_s=5.0, poll_s=0.01)
        assert lw.parse_answer(b.ask(lw.png_bytes(np.zeros((4, 4, 3), np.uint8)), lw.PROMPT)) == {"anything_there": True, "what": "a ball"}
        assert host.calls == [None] and (tmp_path / "resp_001.json").exists()
    finally:
        stop.set()


def test_file_bridge_without_a_relay_times_out(tmp_path):
    b = lw.FileBridgeVLM(tmp_path, timeout_s=0.05, poll_s=0.01)
    with pytest.raises(TimeoutError):
        b.ask(b"x", "q")


def test_gazebo_script_order_and_cleanup():
    v = (ROOT / "scripts/vlm_landing_check.sh").read_text()
    assert v.index('if [ "${DRY:-0}" = "1" ]') < v.index("gurdy4_gpu_lock") < v.index("ollama_gurdy4.sh start") \
        < v.index('"$PY" scripts/vlm_bridge.py') < v.rindex("gz_test_main vlm_landing_check landing")
    assert "nvidia-smi" in v and "ollama_gurdy4.sh stop" in v and "STOP" in v and "0.0.0.0" not in v
    assert "pkill" not in v and "killall" not in v and 'ps -o cmd= -p "$BRIDGE_PID"' in v
    assert 'GURDY4_RUN_FLAGS="flight_enabled vlm_landing_check"' in v
    lib = (ROOT / "scripts/lib_gz_test.sh").read_text()
    assert '-e GURDY4_VLM_BRIDGE="${GURDY4_VLM_BRIDGE:-}"' in lib
    m = (ROOT / "scripts/mission_inside.sh").read_text()
    assert '[ "$MISSION" = "landing" ] && WORLD=lab4_air_landing' in m and "*\" vlm_landing_check \"*) ARGS=\"$ARGS down_camera:=true\"" in m


def test_offline_dry_run_passes():
    r = subprocess.run(["nice", "-n", "19", "bash", str(ROOT / "scripts/vlm_landing_check.sh")], cwd=ROOT,
                       capture_output=True, text=True, env={**__import__("os").environ, "DRY": "1"}, timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
    assert "LOCK" not in r.stdout and "offline dry run: PASS" in r.stdout
