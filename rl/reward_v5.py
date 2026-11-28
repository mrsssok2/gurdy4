"""Reward v5 pieces (numpy only: unit-tested on the host without MuJoCo).

v4 tracked the body velocity filtered over 0.2 s with a strict kernel, while the crawl's stride surges by about
+-0.3 m/s inside every gait cycle: even a perfect AVERAGE speed scored almost nothing (docs/rl_walking.md). v5 tracks the
velocity averaged over the last full gait cycle (the same quantity the eval reports), with the legged_gym exponential
kernels of v3; the "commanded but still" penalty uses the same cycle average. Torque / slip / yaw / upright terms are
the v2 / v3 ones (in walk_env).
"""
from __future__ import annotations

from collections import deque

import numpy as np

SIG_LIN, SIG_YAW = 0.001, 0.02          # (m/s)^2, (rad/s)^2: as v3


class CycleAverage:
    """Running mean of (vx, vy, wz) over the last n policy steps (one gait cycle)."""

    def __init__(self, n: int):
        self.n = max(1, int(n))
        self.buf: deque = deque(maxlen=self.n)
        self.sum = np.zeros(3)

    def reset(self):
        self.buf.clear()
        self.sum[:] = 0.0

    def push(self, v):
        v = np.asarray(v, float)
        if len(self.buf) == self.n:
            self.sum -= self.buf[0]
        self.buf.append(v)
        self.sum += v
        return self.mean()

    def mean(self):
        return self.sum / max(1, len(self.buf))

    @property
    def full(self):
        return len(self.buf) == self.n


def tracking_terms(cycle_mean, cmd):
    """(track_lin, track_yaw, still) from the cycle-averaged velocity and the command (vx, vy, wz)."""
    m, c = np.asarray(cycle_mean, float), np.asarray(cmd, float)
    track_lin = float(np.exp(-np.sum((m[:2] - c[:2]) ** 2) / SIG_LIN))
    track_yaw = float(np.exp(-(m[2] - c[2]) ** 2 / SIG_YAW))
    lin_still = np.linalg.norm(c[:2]) > 0.05 and np.linalg.norm(m[:2]) < 0.02
    yaw_still = abs(c[2]) > 0.15 and abs(m[2]) < 0.05
    return track_lin, track_yaw, float(lin_still or yaw_still)
