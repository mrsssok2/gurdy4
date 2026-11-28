"""Gentle crawl (flag gentle_crawl) vs v1: gait geometry and the torque prediction, MuJoCo-free (URDF geometry).
The torque numbers are model PREDICTIONS calibrated on one MuJoCo measurement (scripts/gait_torque_study.py)."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT))

from crawl import PRESETS, Crawl, geometry_from_urdf  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402

MODEL = URDFModel.from_xacro()
GEOM = geometry_from_urdf(MODEL)
CMDS = [(0.10, 0.0, 0.0), (-0.10, 0.0, 0.0), (0.0, 0.08, 0.0), (0.0, 0.0, 0.4)]


def crawl(preset):
    return Crawl(None, preset=preset, geometry=GEOM)


@pytest.mark.parametrize("preset", ["v1", "gentle", "gentle25"])
def test_one_foot_up_at_a_time_and_lift_and_stroke_limits(preset):
    c = crawl(preset)
    for cmd in CMDS:
        z0 = c.neutral[:, 2]
        xy = []
        for t in np.arange(0, 2 * c.t_cycle, 0.005):
            f = c.feet(t, cmd)
            up = f[:, 2] - z0
            assert (up > 1e-4).sum() <= 1 and up.max() <= c.lift_m + 1e-9
            xy.append(f[:, :2])
        xy = np.array(xy)
        span = (xy.max(axis=0) - xy.min(axis=0))           # per foot, per axis: stroke + sway towards / away
        assert np.all(span <= c.stroke_max + 2 * c.sway_m + 1e-6), span


@pytest.mark.parametrize("preset", ["v1", "gentle", "gentle25"])
def test_zero_command_stands_still(preset):
    c = crawl(preset)
    q0 = c.q(0.0, (0, 0, 0))
    for t in np.arange(0, c.t_cycle, 0.05):
        assert np.allclose(c.q(t, (0, 0, 0)), q0)


@pytest.mark.parametrize("preset", ["v1", "gentle", "gentle25"])
def test_joint_targets_inside_the_urdf_limits(preset):
    c = crawl(preset)
    lim = {n: (j.lower, j.upper) for n, j in MODEL.joints.items()}
    names = [f"{j}_{i}" for i in range(4) for j in ("hip_yaw", "hip_pitch", "knee")]
    for cmd in CMDS:
        for t in np.arange(0, c.t_cycle, 0.01):
            for n, v in zip(names, c.q(t, cmd)):
                assert lim[n][0] - 1e-6 <= v <= lim[n][1] + 1e-6, (preset, cmd, n, v)


def test_gentle_is_slower_lower_and_keeps_the_balance_margin():
    g, v = PRESETS["gentle"], PRESETS["v1"]
    assert g["t_cycle"] > v["t_cycle"] and g["lift_m"] < v["lift_m"] and g["sway_m"] >= v["sway_m"]
    assert g["sway_m"] >= 0.025                                     # CoM margin with one foot up (leg_load check >= 20 mm)
    assert crawl("gentle").speed_capacity() == pytest.approx(0.05 / (0.75 * 1.2))


def test_torque_model_calibration_and_two_point_refit():
    import gait_torque_study as G
    cal, stand = G.calibrate()
    walk, _ = G.measured()
    v1, _ = G.predict(PRESETS["v1"], cal, stand)
    assert all(v1[j] == pytest.approx(walk[j]) for j in G.JOINTS)    # reproduces the first measurement
    fit = G.refit()
    for preset, m in (("v1", walk), ("gentle", G.MEASURED_GENTLE)):  # the refit goes through both measurements
        p, _ = G.predict_refit(PRESETS[preset], fit)
        assert all(p[j] == pytest.approx(m[j]) for j in G.JOINTS), (preset, p)
    g25, _ = G.predict_refit(PRESETS["gentle25"], fit)
    assert all(g25[j] < G.MEASURED_GENTLE[j] for j in G.JOINTS)    # less sway -> less torque, still an estimate


def test_gentle25_is_gentle_with_less_sway_and_keeps_the_margin():
    g, f = PRESETS["gentle"], PRESETS["gentle25"]
    assert {k: v for k, v in f.items() if k != "sway_m"} == {k: v for k, v in g.items() if k != "sway_m"}
    assert f["sway_m"] == 0.025 and f["sway_m"] > 0.020             # leg_load CoM margin check is 20 mm


def test_flag_off_by_default_and_env_default_is_v1():
    import yaml
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["gentle_crawl"] is False
    src = (ROOT / "rl/crawl.py").read_text()
    assert 'def __init__(self, m=None, preset="v1"' in src


def test_preset_eval_script_dry_run_and_unknown_preset():
    import subprocess
    sh = str(ROOT / "scripts/eval_crawl_preset.sh")
    r = subprocess.run(["bash", sh], env={**__import__("os").environ, "DRY": "1"}, capture_output=True, text=True)
    assert r.returncode == 0 and "presets: gentle25 gentle v1" in r.stdout
    r = subprocess.run(["bash", sh, "nope"], env={**__import__("os").environ, "DRY": "1"}, capture_output=True, text=True)
    assert r.returncode == 2 and "unknown preset nope" in r.stdout
    src = "\n".join(l.split("#", 1)[0] for l in (ROOT / "scripts/eval_crawl_preset.sh").read_text().splitlines())
    assert src.index("gurdy4_gpu_lock") < src.index("docker run") and "--scripted --crawl" in src
