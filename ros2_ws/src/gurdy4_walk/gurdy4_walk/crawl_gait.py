"""Scripted crawl gait for the mission / mode-switch stack (flag gentle_crawl): joint targets for the 12 leg joints from
the SAME crawl as the MuJoCo work (rl/crawl.py, preset "gentle25": 1.2 s cycle, 12 mm lift, 25 mm sway; measured in
MuJoCo 46 / 19 / 41 % of rating forward, 0.043 m/s, 0 falls). Geometry from the URDF (gurdy4_core), numpy only.

* targets(dt, cmd_body): body-frame command (vx, vy, wz) -> [[hip_yaw, hip_pitch, knee] x 4]. The gait clock runs only
  while a non-zero command is given; a zero command returns the stand pose at once (the crawl's zero-command stance
  is all-zero joints = robot.yaml "stand").
* Speed: the stroke is clipped (50 mm per stance), so any command above ~0.05 m/s gives the crawl's capacity.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT, ROOT / "rl"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from crawl import PRESETS, Crawl, geometry_from_urdf  # noqa: E402  (rl/crawl.py: the single gait definition)

DEFAULT_PRESET = "gentle25"


class CrawlGait:
    def __init__(self, preset: str = DEFAULT_PRESET, model=None):
        if preset not in PRESETS:
            raise ValueError(f"unknown crawl preset {preset}")
        self.preset = preset
        self.crawl = Crawl(None, preset=preset, geometry=geometry_from_urdf(model))
        self.t = 0.0
        self.active = False

    @property
    def speed_capacity(self):
        return self.crawl.speed_capacity()

    def targets(self, dt, cmd_body):
        cmd = tuple(float(c) for c in cmd_body)
        if any(abs(c) > 1e-9 for c in cmd):
            self.t += dt
            self.active = True
            q = self.crawl.q(self.t, cmd)
        else:
            self.t, self.active = 0.0, False
            self.crawl.q_prev[:] = 0.0
            q = self.crawl.q(0.0, (0.0, 0.0, 0.0))
        return [[float(q[3 * i + k]) for k in range(3)] for i in range(4)]
