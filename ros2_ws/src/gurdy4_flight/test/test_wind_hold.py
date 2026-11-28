"""Wind on the numpy model (INC-2026-11-28-15). Flag wind_hold (off): wind feed-forward from attitude
(control.WindObserver) + an authority-bounded, saturation-frozen velocity integrator + position hold after arrival and
during the climb. Measured 2026-11-28 (wind bench, hold at 0.6 m, error over the last 10 s of 40 s):
  steady 2 / 4 / 6 m/s: flag off 28 / 47 / 637 mm (6 m/s still drifting), flag on 3 / 3 / 3 mm.
NOT fixed (honest): gusts to 9 m/s exceed the plugin's force authority (m x 2 m/s^2 = 2.95 N vs ~4.2 N drag); the claw
landing over the box in wind is WORSE with the flag (2 m/s: 19.8 mm, claw missed; flag off 4.5 mm, pass), so the flag
stays off for the claw runs. Thresholds of the existing tests are unchanged."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk", ROOT):
    sys.path.insert(0, str(p))

from gurdy4_flight.control import WindObserver, load_gains  # noqa: E402
from gurdy4_flight.mission_runs import offline_backend  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402


def hover(W, **flags):
    cfg, f, rcfg = load_all(flight_enabled=True, **flags)
    r = offline_backend(cfg, f, rcfg, MockWorld(), (0.0, 0.0))
    mm = ModeManager(r, MockWorld(), cfg, f, rcfg)
    mm.run(1.5)
    assert mm.takeoff(0.6)
    errs, held, t = [], False, 0.0
    while t < 40.0:
        r.m.wind[:] = (W, 0.0, 0.0) if r.armed else 0.0
        r.step(0.05)
        mm.tick(0.05)
        t += 0.05
        if mm.mode.value == "flying" and not held:
            mm.fly_to(0.0, 0.0, 0.6)
            held = True
        if t > 30.0:
            errs.append(math.hypot(r.m.p[0], r.m.p[1]))
    assert mm.mode.value == "flying"
    return float(np.mean(errs)), r


@pytest.mark.parametrize("W", [2.0, 4.0, 6.0])
def test_steady_wind_hover_is_held_with_the_flag(W):
    e, _ = hover(W, wind_hold=True)
    assert e < 0.02, f"{W} m/s: {e * 1000:.0f} mm"                # measured 3 mm


def test_the_known_6_mps_offset_without_the_flag():
    e, _ = hover(6.0)
    assert e > 0.3                                                # 637 mm: the limitation the flag removes


def test_observer_estimates_the_drag_force():
    _, r = hover(4.0, wind_hold=True)
    P = r.m.P
    drag = P.lin_drag * 4.0 + 0.5 * 1.225 * P.cda * 16.0          # quad_model drag at 4 m/s, robot ~still
    assert abs(r._wo.d[0] - drag) / drag < 0.2 and abs(r._wo.d[1]) < 0.05


def test_observer_authority_and_sign():
    vg, _ = load_gains()
    wo = WindObserver(1.5, vg.velocity, vg.max_lin_acc, tau=0.05)
    assert wo.lim == pytest.approx(1.5 * 2.0 / np.array(vg.velocity[:2]))
    tilt = math.radians(5.0)                                      # leaning into a +x wind (thrust tilted to -x)
    R = np.array([[math.cos(tilt), 0, -math.sin(tilt)], [0, 1, 0], [math.sin(tilt), 0, math.cos(tilt)]])
    for _ in range(200):
        ff = wo.update((0.0, 0.0, 0.0), R, 0.01)
    assert wo.d[0] > 0 and ff[0] < 0                              # wind force +x -> push back (bias -x)
    assert wo.d[0] == pytest.approx(1.5 * 9.81 * math.tan(tilt), rel=0.02)
