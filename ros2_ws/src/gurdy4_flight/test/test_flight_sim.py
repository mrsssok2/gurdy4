"""Offline flight-control prototype tests (no Gazebo): rigid-body model + Lee velocity controller (Gazebo plugin
stand-in) + PI position loop + sequencer, with the gains tuned by scripts/tune_flight.py (config/flight.yaml).
About 30 s of wall time in total (physics 500 Hz in Python)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight.control import Mixer, PosGains, load_gains  # noqa: E402
from gurdy4_flight.flight_sim import FlightSim, step_metrics  # noqa: E402
from gurdy4_flight.quad_model import G, make_params  # noqa: E402
from gurdy4_core.robot import budget, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402

VG, PG = load_gains()
MODEL = URDFModel.from_xacro()
P_LAND = make_params("land", model=MODEL)


def sim(P=P_LAND, **kw):
    return FlightSim(P, VG, kw.pop("pg", PG), **kw)


def airborne(s, alt=0.6, settle=3.0):
    s.run(0.3)
    s.takeoff(alt)
    assert s.run(5.0, until=lambda x: x.phase == "hold")
    s.run(settle)
    return s


# ------------------------------------------------------------------ model sanity
def test_params_from_urdf_and_robot_yaml():
    cfg = load_robot()
    assert math.isclose(P_LAND.mass, budget(cfg).mass_kg, rel_tol=1e-9)
    assert P_LAND.kf * P_LAND.w_max ** 2 == pytest.approx(cfg["rotors"]["max_thrust_n"])
    tuck = make_params("tuck", model=MODEL)
    assert tuck.J[0, 0] < P_LAND.J[0, 0] * 0.9                     # tucked legs: ~16 % less roll inertia
    pay = make_params("land", payload_kg=0.1, model=MODEL)
    assert pay.mass == pytest.approx(P_LAND.mass + 0.1) and pay.J[0, 0] > P_LAND.J[0, 0]


def test_mixer_round_trip_and_yaw_sign():
    mx = Mixer(P_LAND.rotor_pos, P_LAND.rotor_dir, P_LAND.km)
    f = mx.mix(14.0, (0.0, 0.0, 0.05), 18.0)
    u = mx.A @ f
    assert u == pytest.approx([14.0, 0.0, 0.0, 0.05], abs=1e-9)


# ------------------------------------------------------------------ takeoff, hover, steps
def test_takeoff_from_stance_reaches_altitude_level():
    s = sim()
    s.run(0.3)
    assert s.m.contacts.all()                                       # standing on 4 feet before takeoff
    s.takeoff(0.6)
    assert s.run(5.0, until=lambda x: x.phase == "hold")
    s.run(3.0)
    assert abs(s.m.feet_height() - 0.6) < 0.05 and s.max_tilt < 3.0
    assert not s.m.contacts.any()


def test_hover_drift_with_sensor_noise():
    s = airborne(sim(noise_v=0.05, noise_p=0.02, seed=1))          # the plugin's default velocity noise order
    p0 = s.m.p.copy()
    s.run(20.0)
    p = s.log.arr("p")[-int(20.0 / 0.01):]
    assert np.max(np.linalg.norm(p[:, :2] - p0[:2], axis=1)) < 0.10
    assert np.max(np.abs(p[:, 2] - p0[2])) < 0.05


def test_position_step_overshoot_and_settling():
    s = airborne(sim())
    t0, x0 = s.m.t, s.m.p[0]
    s.goto(x0 + 1.0, s.m.p[1], 0.6)
    s.run(6.0)
    m = step_metrics(s.log.arr("t"), s.log.arr("p")[:, 0], x0, x0 + 1.0, t0)
    assert m["overshoot"] < 0.10 and m["settle_s"] < 3.5 and m["ss_error"] < 0.03, m


def test_altitude_step_overshoot_and_settling():
    s = airborne(sim())
    t0, z0 = s.m.t, s.m.p[2]
    s.goto(s.m.p[0], s.m.p[1], 1.0)
    s.run(5.0)
    m = step_metrics(s.log.arr("t"), s.log.arr("p")[:, 2], z0, z0 + 0.4, t0)
    assert m["overshoot"] < 0.10 and m["settle_s"] < 3.0, m


def test_waypoints_square_within_limits():
    s = airborne(sim())
    x, y = s.m.p[0], s.m.p[1]
    s.follow([(x + 1, y, 0.6), (x + 1, y + 1, 0.8), (x, y + 1, 0.8), (x, y, 0.6)], tol=0.1)
    assert s.run(30.0, until=lambda q: not q.waypoints and np.linalg.norm(q.m.p[:2] - (x, y)) < 0.05)
    v = s.log.arr("v")
    assert np.max(np.linalg.norm(v[:, :2], axis=1)) <= PG.v_max_xy + 0.1    # indoor speed limit (+ tracking)
    assert np.max(v[:, 2]) <= PG.v_up + 0.1
    assert s.max_tilt < VG.max_tilt_deg


def test_heading_frame_command_like_the_plugin():
    s = airborne(sim())
    s.vc.yaw_sp = math.pi / 2
    s.run(4.0)                                                     # yawed 90 deg (position loop holds xy)
    s.phase = "direct"
    for _ in range(int(2.0 / (s.dt * s.div))):
        s.vc.command(0.5, 0.0, 0.0)                                # heading-frame +x
        m = s.m
        s.f = s.vc.update((m.p, m.v, m.R, m.w), s.dt * s.div, m.thrust_max_now())
        for _ in range(s.div):
            m.step(s.dt, s.f)
    assert s.m.v[1] > 0.4 and abs(s.m.v[0]) < 0.1                 # = world +y


# ------------------------------------------------------------------ landing
def _land(s):
    s.land()
    assert s.run(15.0, until=lambda x: x.phase == "disarmed"), s.events
    return s


def test_landing_touchdown_speed_detection_and_no_bounce():
    s = _land(airborne(sim()))
    assert abs(s.m.first_contact_vz) <= 0.3 and abs(s.m.first_contact_vz) < 0.2     # profile ends at 0.12 m/s
    names = [e[1] for e in s.events]
    assert any(n.startswith("first contact") for n in names) and "touchdown confirmed" in names
    t, fh = s.log.arr("t"), s.log.arr("feet_h")
    t_c = next(e[0] for e in s.events if e[1].startswith("first contact"))
    assert np.max(fh[t > t_c]) < 0.02                              # no bounce above 2 cm
    assert s.m.contacts.all() and s.m.tilt_deg() < 3.0 and np.all(s.f == 0)


def test_emergency_land_touchdown_speed():
    s = airborne(sim(), alt=1.0)
    s.emergency()
    assert s.run(15.0, until=lambda x: x.phase == "disarmed"), s.events
    assert abs(s.m.first_contact_vz) <= 0.3


# ------------------------------------------------------------------ payload 0-100 g
@pytest.mark.parametrize("kg", [0.0, 0.05, 0.10])
def test_carrying_payload_hover_and_land(kg):
    """Payload at the claw; the controller keeps the robot-only mass (the plugin reads the model mass at load)."""
    P = make_params("land", payload_kg=kg, model=MODEL)
    s = airborne(sim(P, mass_ctrl=P_LAND.mass), settle=6.0)
    assert abs(s.m.feet_height() - 0.6) < 0.05                     # the integrator absorbs the extra weight
    _land(s)
    assert abs(s.m.first_contact_vz) <= 0.3


def test_payload_pickup_disturbance():
    s = airborne(sim(), settle=4.0)
    z0 = s.m.feet_height()
    s.attach_payload(make_params("land", payload_kg=0.10, model=MODEL))
    s.run(1.0)
    dip = z0 - min(s.log.arr("feet_h")[-100:])
    s.run(5.0)
    assert dip < 0.10 and abs(s.m.feet_height() - z0) < 0.03, (dip, s.m.feet_height())


def test_without_the_integrator_a_payload_sags():
    """Why the position loop needs ki_z: the plugin's velocity loop alone settles low with 100 g it does not know."""
    pg0 = PosGains(**{**PG.__dict__, "ki_z": 0.0, "ki_xy": 0.0})
    s = airborne(sim(pg=pg0), settle=3.0)
    z0 = s.m.feet_height()
    s.attach_payload(make_params("land", payload_kg=0.10, model=MODEL))
    s.run(6.0)
    expected = 0.10 * G / (VG.velocity[2] * pg0.kp_z)              # v error = dm g / kv; position error = that / kp_z
    sag = z0 - s.m.feet_height()
    assert sag > 0.02 and abs(sag - expected) < 0.02, (sag, expected)


# ------------------------------------------------------------------ wind
def test_wind_gust_recovery():
    s = airborne(sim())
    p0 = s.m.p.copy()
    s.m.wind[:] = (3.0, 0.0, 0.0)
    s.run(1.0)
    s.m.wind[:] = 0.0
    s.run(5.0)
    p = s.log.arr("p")[-600:]
    assert np.max(np.linalg.norm(p[:, :2] - p0[:2], axis=1)) < 0.35
    assert np.linalg.norm(s.m.p[:2] - p0[:2]) < 0.05


def test_steady_wind_is_held_by_the_integrator():
    s = airborne(sim())
    p0 = s.m.p.copy()
    s.m.wind[:] = (1.0, 0.5, 0.0)
    s.run(12.0)
    assert np.linalg.norm(s.m.p[:2] - p0[:2]) < 0.05


# ------------------------------------------------------------------ saturation and battery
def test_motor_saturation_keeps_attitude():
    """Weak motors (T/W ~1.5 with payload) + an aggressive climb and yaw command: the mixer saturates, gives up yaw,
    keeps roll / pitch; no flip."""
    P = make_params("land", payload_kg=0.1, model=MODEL)
    P.kf *= 0.30
    s = sim(P)
    s.run(0.3)
    s.takeoff(0.6)
    s.run(5.0)
    s.phase = "direct"
    for _ in range(int(3.0 / (s.dt * s.div))):
        s.vc.command(0.0, 0.0, 2.0, yaw_rate=3.0)
        m = s.m
        s.f = s.vc.update((m.p, m.v, m.R, m.w), s.dt * s.div, m.thrust_max_now())
        for _ in range(s.div):
            m.step(s.dt, s.f)
    assert s.vc.mixer.saturated > 0
    assert s.m.tilt_deg() < 10.0 and s.m.R[2, 2] > 0.95


def test_battery_sag_lowers_the_thrust_ceiling_but_hover_holds():
    full = airborne(sim(soc0=1.0))
    low = airborne(sim(soc0=0.15))
    assert low.m.v_loaded < full.m.v_loaded - 2.0                  # 6S: ~25 V vs ~21.5 V under hover load
    assert low.m.thrust_max_now() < 0.85 * full.m.thrust_max_now()
    assert abs(low.m.feet_height() - 0.6) < 0.05
    assert low.m.thrust_max_now() * 4 / (low.m.P.mass * G) > 2.0   # T/W still >= 2 at 15 %


def test_hover_power_and_flight_time_match_the_budget():
    s = airborne(sim(), settle=2.0)
    e0, t0 = s.m.energy_j, s.m.t
    s.run(20.0)
    p_avg = (s.m.energy_j - e0) / (s.m.t - t0)
    b = budget(load_robot())
    assert abs(p_avg - b.hover_w_empty) / b.hover_w_empty < 0.05, (p_avg, b.hover_w_empty)


def test_tucked_legs_hover():
    P = make_params("tuck", model=MODEL)
    s = airborne(sim(P))
    assert abs(s.m.feet_height() - 0.6) < 0.06 and s.max_tilt < 3.0


def test_flight_xacro_gains_match_flight_yaml():
    """The Gazebo plugin gets exactly the offline-tuned gains."""
    import xml.etree.ElementTree as ET
    from gurdy4_core.urdf_model import expand_xacro
    import yaml
    d = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/flight.yaml").read_text())["velocity_controller"]
    root = ET.fromstring(expand_xacro(gazebo=True))
    pl = next(p for p in root.iter("plugin") if p.get("name", "").endswith("MulticopterVelocityControl"))
    for tag in ("velocityGain", "attitudeGain", "angularRateGain", "maximumLinearAcceleration"):
        got = [float(x) for x in pl.find(tag).text.split()]
        assert got == pytest.approx(d[tag], rel=1e-6), tag
