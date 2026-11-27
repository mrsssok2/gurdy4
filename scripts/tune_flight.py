#!/usr/bin/env python3
"""Offline gain tuning for the flight prototype (seconds; no Gazebo). Grid searches, in order:
  1. inner attitude / rate gains from a target natural frequency (omega_n) and damping (zeta): kR = J omega^2,
     kw = 2 zeta omega J (per axis, from the URDF inertia), scored on a hover -> 0.5 m/s velocity step;
  2. the velocity gain kv (N per m/s), same step;
  3. the position loop (kp_xy, ki_xy, kp_z, ki_z), scored on a 1 m position step + a 0.4 m altitude step.
Writes ros2_ws/src/gurdy4_flight/config/flight.yaml (gains + the metrics they reached) with --write.
    .venv/bin/python scripts/tune_flight.py [--write]
"""
import argparse
import itertools
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))

from gurdy4_flight.control import PosGains, VelGains  # noqa: E402
from gurdy4_flight.flight_sim import FlightSim, step_metrics  # noqa: E402
from gurdy4_flight.quad_model import make_params  # noqa: E402

OUT = ROOT / "ros2_ws/src/gurdy4_flight/config/flight.yaml"


def inner_gains(J, wn_xy, zeta_xy, wn_z=4.0, zeta_z=1.0):
    d = J.diagonal()
    att = (d[0] * wn_xy ** 2, d[1] * wn_xy ** 2, d[2] * wn_z ** 2)
    rate = (2 * zeta_xy * wn_xy * d[0], 2 * zeta_xy * wn_xy * d[1], 2 * zeta_z * wn_z * d[2])
    return att, rate


def hover_sim(P, vg, pg=None, alt=0.6):
    s = FlightSim(P, vg, pg or PosGains())
    s.run(0.3)
    s.takeoff(alt)
    s.run(4.0, until=lambda x: x.phase == "hold")
    s.run(2.0)
    return s


def vel_step(P, vg, v=0.5, T=4.0):
    """Hover, then a direct velocity command (bypassing the position loop): the plugin's own response."""
    s = hover_sim(P, vg)
    t0 = s.m.t
    s.phase = "direct"
    k = 0
    tl, vx, tilt = [], [], 0.0
    while s.m.t - t0 < T:
        if k % s.div == 0:
            s.vc.command(v, 0.0, 0.0)
            m = s.m
            s.f = s.vc.update((m.p, m.v, m.R, m.w), s.dt * s.div, m.thrust_max_now())
        s.m.step(s.dt, s.f)
        tl.append(s.m.t)
        vx.append(s.m.v[0])
        tilt = max(tilt, s.m.tilt_deg())
        k += 1
    met = step_metrics(np.array(tl), np.array(vx), 0.0, v, t0)
    met["max_tilt_deg"] = tilt
    met["sat"] = s.vc.mixer.saturated
    return met


def gust_dev(P, vg, pg=None, wind=3.0, dur=1.0):
    """Max horizontal deviation after a 1 s, 3 m/s gust while holding position."""
    s = hover_sim(P, vg, pg or PosGains(kp_xy=0.8, ki_xy=0.05, kp_z=1.6))
    p0 = s.m.p.copy()
    s.m.wind[:] = (wind, 0, 0)
    s.run(dur)
    s.m.wind[:] = 0
    s.run(4.0)
    p, t = s.log.arr("p"), s.log.arr("t")
    m = t > t[-1] - 5.0
    return float(np.max(np.linalg.norm(p[m, :2] - p0[:2], axis=1))), s.max_tilt


def z_step(P, vg, pg):
    s = hover_sim(P, vg, pg)
    t1, z1 = s.m.t, s.m.p[2]
    s.goto(s.m.p[0], s.m.p[1], 1.0)
    s.run(5.0)
    t, p = s.log.arr("t"), s.log.arr("p")
    return step_metrics(t, p[:, 2], z1, z1 + 0.4, t1)


def pos_step(P, vg, pg):
    s = hover_sim(P, vg, pg)
    t0 = s.m.t
    x0, z0 = s.m.p[0], s.m.p[2]
    s.goto(1.0 + s.m.p[0], s.m.p[1], 0.6)
    s.run(7.0)
    L = s.log
    t, p = L.arr("t"), L.arr("p")
    mx = step_metrics(t, p[:, 0], x0, x0 + 1.0, t0)
    zdev = float(np.max(np.abs(p[t >= t0, 2] - z0)))
    t1 = s.m.t
    z1 = s.m.p[2]
    s.goto(s.m.p[0], s.m.p[1], 1.0)
    s.run(5.0)
    t, p = s.log.arr("t"), s.log.arr("p")
    mz = step_metrics(t, p[:, 2], z1, z1 + 0.4, t1)
    return {"x_overshoot": mx["overshoot"], "x_settle_s": mx["settle_s"], "x_rise_s": mx["rise_s"], "x_ss": mx["ss_error"],
            "alt_dev_m": zdev, "z_overshoot": mz["overshoot"], "z_settle_s": mz["settle_s"], "z_ss": mz["ss_error"]}


def main(write=False):
    P = make_params("land")
    best = None
    print("1. inner loop (omega_n, zeta): 0.5 m/s velocity step + 3 m/s 1 s gust, kv = 2.7")
    for wn, z in itertools.product((10, 15, 20, 25), (0.7, 0.9, 1.1)):
        att, rate = inner_gains(P.J, wn, z)
        met = vel_step(P, VelGains(attitude=att, angular_rate=rate))
        gd, _ = gust_dev(P, VelGains(attitude=att, angular_rate=rate))
        # rate-loop bandwidth 2 zeta wn must stay well under the motor bandwidth (1 / time_constant_up = 80 rad/s)
        lag_pen = 100 if 2 * z * wn > 0.5 / P.tau_up else 0
        score = met["settle_s"] + 5 * met["overshoot"] + 10 * gd + lag_pen + (100 if met["max_tilt_deg"] > 30 else 0)
        print(f"   wn {wn:>2} zeta {z}: overshoot {met['overshoot']:.3f} settle {met['settle_s']:.2f} s ss {met['ss_error']:.3f} gust dev {gd:.3f} m tilt {met['max_tilt_deg']:.1f}")
        if best is None or score < best[0]:
            best = (score, wn, z)
    _, wn, z = best
    att, rate = inner_gains(P.J, wn, z)
    print(f"   -> wn {wn}, zeta {z}")
    print("2. velocity gain kv")
    bestv = None
    for kv in (2.0, 2.7, 3.5, 4.5, 5.5, 7.0):
        met = vel_step(P, VelGains(velocity=(kv, kv, kv), attitude=att, angular_rate=rate))
        score = met["settle_s"] + 5 * met["overshoot"] + 5 * met["ss_error"] + (100 if met["max_tilt_deg"] > 20 else 0)
        print(f"   kv {kv}: overshoot {met['overshoot']:.3f} settle {met['settle_s']:.2f} s rise {met['rise_s']:.2f} s ss {met['ss_error']:.3f} tilt {met['max_tilt_deg']:.1f} sat {met['sat']}")
        if bestv is None or score < bestv[0]:
            bestv = (score, kv, met)
    _, kv, vmet = bestv
    print(f"   -> kv {kv}")
    print("2b. z velocity gain on a 0.4 m altitude step (kp_z 1.6)")
    bestz = None
    for kvz in (2.7, 3.5, 4.5, 5.5):
        met = z_step(P, VelGains(velocity=(kv, kv, kvz), attitude=att, angular_rate=rate), PosGains(kp_xy=0.8, ki_xy=0.05, kp_z=1.6))
        score = met["settle_s"] + 20 * met["overshoot"] + 10 * met["ss_error"]
        print(f"   kv_z {kvz}: overshoot {met['overshoot']:.3f} settle {met['settle_s']:.2f} s ss {met['ss_error']:.3f}")
        if bestz is None or score < bestz[0]:
            bestz = (score, kvz)
    kvz = bestz[1]
    vg = VelGains(velocity=(kv, kv, kvz), attitude=att, angular_rate=rate)
    print(f"   -> kv_z {kvz}")
    print("3. position loop")
    bestp = None
    for kp, ki, kpz in itertools.product((0.6, 0.8, 1.2), (0.05, 0.15), (1.2, 1.6, 2.0)):
        pg = PosGains(kp_xy=kp, ki_xy=ki, kp_z=kpz, ki_z=0.5)
        met = pos_step(P, vg, pg)
        score = (met["x_settle_s"] + 20 * met["x_overshoot"] + 10 * met["x_ss"] + 10 * met["alt_dev_m"] + met["z_settle_s"]
                 + 20 * met["z_overshoot"] + 10 * met["z_ss"])
        print(f"   kp {kp} ki {ki} kpz {kpz}: x over {met['x_overshoot']:.3f} settle {met['x_settle_s']:.2f} ss {met['x_ss']:.3f} | alt dev {met['alt_dev_m']:.3f} | z over {met['z_overshoot']:.3f} settle {met['z_settle_s']:.2f} ss {met['z_ss']:.3f}")
        if bestp is None or score < bestp[0]:
            bestp = (score, pg, met)
    _, pg, pmet = bestp
    print(f"   -> kp_xy {pg.kp_xy} ki_xy {pg.ki_xy} kp_z {pg.kp_z}")
    doc = {
        "note": "GENERATED by scripts/tune_flight.py on the offline model (estimates for drag / contact / battery). "
                "Velocity / attitude / rate gains are in the units of gz MulticopterVelocityControl "
                "(velocityGain N/(m/s), attitudeGain N.m/rad, angularRateGain N.m/(rad/s)) assuming rotors_simulator "
                "normalisation: verify in S3.",
        "inner": {"omega_n_xy": float(wn), "zeta_xy": float(z), "omega_n_yaw": 4.0, "zeta_yaw": 1.0},
        "velocity_controller": {"velocityGain": [round(float(kv), 3), round(float(kv), 3), round(float(kvz), 3)], "attitudeGain": [round(float(a), 4) for a in att],
                                "angularRateGain": [round(float(r), 4) for r in rate], "maximumLinearAcceleration": [2.0, 2.0, 2.0],
                                "max_tilt_deg": 25.0},
        "position_loop": {"kp_xy": pg.kp_xy, "ki_xy": pg.ki_xy, "kp_z": pg.kp_z, "ki_z": pg.ki_z, "i_max": pg.i_max,
                          "v_max_xy": pg.v_max_xy, "v_up": pg.v_up, "v_down": pg.v_down},
        "metrics": {"velocity_step_0.5": {k: round(float(v), 3) for k, v in vmet.items()},
                    "position_step_1m_and_alt_0.4m": {k: round(float(v), 3) for k, v in pmet.items()}},
    }
    print(yaml.safe_dump(doc, sort_keys=False))
    if write:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text("# " + doc.pop("note") + "\n" + yaml.safe_dump(doc, sort_keys=False))
        print(f"wrote {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    main(ap.parse_args().write)
