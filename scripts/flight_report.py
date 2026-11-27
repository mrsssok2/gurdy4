#!/usr/bin/env python3
"""Print the offline flight-prototype numbers (markdown) for docs/flight_control.md: the same scenarios as
ros2_ws/src/gurdy4_flight/test/test_flight_sim.py, reporting the measured values instead of pass / fail."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
sys.path.insert(0, str(ROOT))

from gurdy4_core.robot import budget, load_robot  # noqa: E402
from gurdy4_core.urdf_model import URDFModel  # noqa: E402
from gurdy4_flight.control import PosGains, load_gains  # noqa: E402
from gurdy4_flight.flight_sim import FlightSim, step_metrics  # noqa: E402
from gurdy4_flight.quad_model import G, make_params  # noqa: E402

VG, PG = load_gains()
M = URDFModel.from_xacro()
P0 = make_params("land", model=M)


def up(P=P0, alt=0.6, settle=3.0, **kw):
    s = FlightSim(P, VG, kw.pop("pg", PG), **kw)
    s.run(0.3)
    s.takeoff(alt)
    s.run(5.0, until=lambda x: x.phase == "hold")
    s.run(settle)
    return s


rows = []
s = up(noise_v=0.05, noise_p=0.02, seed=1)
p0 = s.m.p.copy()
s.run(20.0)
p = s.log.arr("p")[-2000:]
rows.append(("hover drift, 20 s, velocity noise 0.05 m/s + position noise 0.02 m",
             f"max xy {np.max(np.linalg.norm(p[:, :2] - p0[:2], axis=1)) * 100:.1f} cm, max z {np.max(np.abs(p[:, 2] - p0[2])) * 100:.1f} cm"))
s = up()
t0, x0 = s.m.t, s.m.p[0]
s.goto(x0 + 1, s.m.p[1], 0.6)
s.run(6.0)
m = step_metrics(s.log.arr("t"), s.log.arr("p")[:, 0], x0, x0 + 1, t0)
rows.append(("1 m position step", f"overshoot {m['overshoot'] * 100:.1f} %, rise {m['rise_s']:.2f} s, settle (5 %) {m['settle_s']:.2f} s"))
s = up()
t0, z0 = s.m.t, s.m.p[2]
s.goto(s.m.p[0], s.m.p[1], 1.0)
s.run(5.0)
m = step_metrics(s.log.arr("t"), s.log.arr("p")[:, 2], z0, z0 + 0.4, t0)
rows.append(("0.4 m altitude step", f"overshoot {m['overshoot'] * 100:.1f} %, settle {m['settle_s']:.2f} s"))
for name, alt, fn in (("landing", 0.6, "land"), ("emergency landing from 1.0 m", 1.0, "emergency")):
    s = up(alt=alt)
    getattr(s, fn)()
    s.run(15.0, until=lambda x: x.phase == "disarmed")
    tc = next(e[0] for e in s.events if e[1].startswith("first contact"))
    td = next(e[0] for e in s.events if e[1] == "touchdown confirmed")
    rows.append((name, f"touchdown {abs(s.m.first_contact_vz):.3f} m/s, confirmed {td - tc:.2f} s after first contact, max bounce "
                 f"{np.max(s.log.arr('feet_h')[s.log.arr('t') > tc]) * 100:.1f} cm"))
for kg in (0.05, 0.10):
    P = make_params("land", payload_kg=kg, model=M)
    s = up(P, settle=6.0, mass_ctrl=P0.mass)
    h = s.m.feet_height()
    s.land()
    s.run(15.0, until=lambda x: x.phase == "disarmed")
    rows.append((f"carry {int(kg * 1000)} g (unknown to the velocity loop)", f"hover {h:.3f} m (sp 0.6), touchdown {abs(s.m.first_contact_vz):.3f} m/s"))
s = up(settle=4.0)
z0 = s.m.feet_height()
s.attach_payload(make_params("land", payload_kg=0.1, model=M))
s.run(1.0)
dip = z0 - min(s.log.arr("feet_h")[-100:])
s.run(5.0)
rows.append(("100 g picked up in hover", f"dip {dip * 100:.1f} cm, error after 6 s {abs(s.m.feet_height() - z0) * 100:.1f} cm"))
pg0 = PosGains(**{**PG.__dict__, "ki_z": 0.0, "ki_xy": 0.0})
s = up(pg=pg0)
z0 = s.m.feet_height()
s.attach_payload(make_params("land", payload_kg=0.1, model=M))
s.run(6.0)
rows.append(("... same without the integrator", f"steady sag {(z0 - s.m.feet_height()) * 100:.1f} cm (theory dm g / (kv_z kp_z) = {0.1 * G / (VG.velocity[2] * pg0.kp_z) * 100:.1f} cm)"))
s = up()
p0 = s.m.p.copy()
s.m.wind[:] = (3, 0, 0)
s.run(1.0)
s.m.wind[:] = 0
s.run(5.0)
p = s.log.arr("p")[-600:]
rows.append(("3 m/s gust for 1 s", f"max xy {np.max(np.linalg.norm(p[:, :2] - p0[:2], axis=1)) * 100:.1f} cm, after 5 s {np.linalg.norm(s.m.p[:2] - p0[:2]) * 100:.1f} cm, max tilt {s.max_tilt:.1f} deg"))
s = up()
p0 = s.m.p.copy()
s.m.wind[:] = (1.0, 0.5, 0)
s.run(12.0)
rows.append(("steady wind 1.1 m/s, 12 s", f"offset {np.linalg.norm(s.m.p[:2] - p0[:2]) * 100:.1f} cm"))
full, low = up(soc0=1.0), up(soc0=0.15)
rows.append(("battery 100 % vs 15 %", f"loaded {full.m.v_loaded:.1f} V vs {low.m.v_loaded:.1f} V; thrust ceiling {full.m.thrust_max_now() * 4 / (P0.mass * G):.2f} vs {low.m.thrust_max_now() * 4 / (P0.mass * G):.2f} x weight; hover held ({low.m.feet_height():.3f} m)"))
s = up(settle=2.0)
e0, t0 = s.m.energy_j, s.m.t
s.run(20.0)
pw = (s.m.energy_j - e0) / (s.m.t - t0)
b = budget(load_robot())
rows.append(("hover power", f"{pw:.0f} W (budget {b.hover_w_empty:.0f} W) -> {0.8 * b.__dict__['flight_min_empty'] * b.hover_w_empty / pw / 0.8:.1f} min"))
print("| scenario | measured on the offline model |\n|---|---|")
for a, c in rows:
    print(f"| {a} | {c} |")
