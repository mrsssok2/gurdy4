"""Regression for INC-2026-11-28-14: the numpy model's standing robot crept ~9 mm/s sideways with NO command. Cause: the
tangential foot damper was integrated explicitly and was unstable at the 2 ms step (c r^2 dt / J = 5.5 about x), a
period-2 limit cycle bounded by Coulomb friction. Now integrated implicitly (quad_model.py)."""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk", ROOT):
    sys.path.insert(0, str(p))

from gurdy4_flight.mission_runs import offline_backend  # noqa: E402
from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockWorld  # noqa: E402


def robot(**kw):
    cfg, f, rcfg = load_all()
    r = offline_backend(cfg, f, rcfg, MockWorld(), (0.0, 0.0))
    return r, ModeManager(r, MockWorld(), cfg, f, rcfg)


def test_idle_60_s_drifts_under_1_mm_per_s():
    r, mm = robot()
    p0 = r.m.p.copy()
    for _ in range(1200):                      # 60 s, no command, the manager ticking as in every mission
        r.step(0.05)
        mm.tick(0.05)
    d = math.hypot(*(r.m.p[:2] - p0[:2]))
    assert d / 60.0 < 0.001, f"{d * 1000:.1f} mm in 60 s"
    assert not [e for e in mm.events if e[1] == "mode"]


def test_no_period_two_oscillation_at_rest():
    r, _ = robot()
    r.step(5.0)
    ws = []
    for _ in range(6):
        r._substep(r.dt)
        ws.append(r.m.w.copy())
    assert max(np.abs(w).max() for w in ws) < 1e-3      # was +-0.22 rad/s, flipping sign every substep


def test_friction_still_holds_a_push_and_stops_a_slide():
    r, _ = robot()
    r.step(2.0)
    r.m.v[:2] = (0.2, -0.1)                    # a sideways kick: the feet must stop it quickly, without ringing
    r.step(0.2)
    assert np.linalg.norm(r.m.v[:2]) < 0.005
    p0 = r.m.p.copy()
    r.m.ext_force[:] = (1.0, 0.0, 0.0)         # 1 N push, well under mu x weight (11.6 N): static, only slow creep
    r.step(2.0)
    assert abs(r.m.p[0] - p0[0]) / 2.0 < 0.002     # viscous creep F / (4 ct) = 1.25 mm/s (measured 1.30)
