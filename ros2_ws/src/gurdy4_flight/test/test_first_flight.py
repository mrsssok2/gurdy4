"""First-flight mission + grader, on the offline backend (no ROS / Gazebo): the sequence completes and passes on the
nominal model, and the grader FAILS when it should (weak motors, wind drift, an altitude error, no flag)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT / "scripts"))

import first_flight as ff  # noqa: E402  (scripts/first_flight.py)
from gurdy4_flight.first_flight import Mission, evaluate, load_cfg, quat_to_rpy  # noqa: E402

CFG = load_cfg()


def test_thresholds_file_is_complete():
    assert CFG["sequence"]["target_alt_m"] == 1.0 and CFG["sequence"]["hover_s"] == 10.0
    assert set(CFG["pass"]) == {"alt_err_max_m", "alt_err_rms_m", "xy_drift_max_m", "tilt_max_deg",
                                "touchdown_vz_max_mps", "landing_offset_max_m"}
    assert CFG["abort"]["alt_max_m"] <= 1.6                       # indoor cap 1.5 m AGL + margin, never more


def test_quaternion_round_trip():
    a = ff.rot_to_quat(np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]))
    assert quat_to_rpy(*a)[2] == pytest.approx(math.pi / 2)


def test_offline_nominal_flight_passes(tmp_path):
    res = ff.run_offline(CFG, tmp_path)
    assert res["pass"], res["checks"]
    phases = [e[1] for e in res["events"]]
    assert phases == ["arm", "climb", "settle", "hover", "land", "disarm", "done"]
    assert (tmp_path / "flight_log.csv").read_text().startswith("t,phase,x,y,z")
    assert (tmp_path / "summary.json").exists() and "PASS" in (tmp_path / "summary.md").read_text()


def test_weak_motors_fail_safely(tmp_path):
    """Thrust for only 0.95 x the weight (never lifts off): climb timeout -> abort = emergency descent + disarm, FAIL.
    (1.05 x still climbs at 0.4 m/s and passes in the model.)"""
    from gurdy4_flight.quad_model import make_params
    P = make_params("land")
    scale = 0.95 * P.mass * 9.81 / (4 * P.kf * P.w_max ** 2)
    res = ff.run_offline(CFG, tmp_path, thrust_scale=scale)
    assert not res["pass"]
    assert "abort" in [e[1] for e in res["events"]] and res["events"][-1][1] == "done"   # still landed + disarmed
    assert "did not reach" in res["abort_reason"]


def test_strong_wind_offset_is_caught_with_the_flag_off(tmp_path):
    """6 m/s steady wind, default controller: the hover sits ~0.45 m downwind (the position integrator only runs
    within i_zone = 0.2 m, so it never removes a bigger steady offset). The grader must FAIL it (landing offset)."""
    res = ff.run_offline(CFG, tmp_path, wind=6.0)
    assert not res["pass"] and not res["checks"]["landing_offset_m"]["ok"]
    assert res["checks"]["touchdown_vz_mps"]["value"] is not None     # measured even when landing tilted


def _hover_offset(out):
    import csv
    rows = [r for r in csv.DictReader(open(out / "flight_log.csv")) if r["phase"] == "hover"]
    return abs(float(rows[-1]["x"])) if rows else None          # takeoff x = 0 in the offline model


def test_pos_integrator_steady_reduces_the_wind_offset(tmp_path):
    """Flag on: the integrator also runs outside i_zone while steady. In the 13 s settle + hover it removes part of
    the 0.45 m offset (ki_xy 0.05 is slow and i_max 0.5 m/s is just under what 6 m/s needs): >= 25 % less. It stays
    OFF by default (not tuned or held-out tested)."""
    ff.run_offline(CFG, tmp_path / "off", wind=6.0)
    ff.run_offline(CFG, tmp_path / "on", wind=6.0, flags={"pos_integrator_steady": True})
    off, on = _hover_offset(tmp_path / "off"), _hover_offset(tmp_path / "on")
    assert off > 0.3 and on < 0.75 * off, (off, on)


def test_grader_fails_an_altitude_error():
    m = Mission(CFG)
    m.p0, m.phase, m.touchdown_vz = np.zeros(3), "done", -0.1
    m.events = [(0, "arm"), (1, "climb"), (2, "settle"), (3, "hover"), (13, "land"), (16, "disarm"), (18, "done")]
    for k in range(501):
        t = 3 + k * 0.02
        m.rows.append([t, "hover", 0.0, 0.0, 1.0 + 0.12 * math.sin(t), 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0])
    m.rows.append([18.0, "done", 0.0, 0.0, 0.16, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
    res = evaluate(m)
    assert not res["pass"] and not res["checks"]["alt_err_max_m"]["ok"] and res["checks"]["xy_drift_max_m"]["ok"]


def test_robot_that_never_stands_still_is_an_error():
    m = Mission(CFG)
    for k in range(2000):
        t = k * 0.02
        m.step(t, (0.1 * math.sin(3 * t), 0.0, 0.16), (0, 0, 0, 1))
        if m.done:
            break
    assert m.phase == "error" and "stood still" in m.abort_reason
    assert not evaluate(m)["pass"]


def test_refuses_without_the_flag(capsys):
    assert ff.main(["--offline"]) == 2
    assert "flight_enabled is off" in capsys.readouterr().out
