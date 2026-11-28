"""Reward v6 pieces (numpy only: unit-tested on the host without MuJoCo). docs/results/2026-11-28f_colab_v5_s1_eval.md:
v5 over the gentle crawl got WORSE with training. The commands (up to 0.15 m/s) exceeded the crawl's 0.056 m/s, so the
residual stretched the gait (torque back to 63 %, 82 % of steps > 90 %, yaw drift), the torque terms were ~10x weaker
than tracking, the yaw kernel let 0.07 rad/s drift earn 0.78, and the residual fidgeted at zero command.

v6 = v5 (tracking on the velocity averaged per gait cycle) plus:
* commands only inside what the base crawl can do: |vx|, |vy| <= 0.9 x its speed capacity, |wz| <= 0.3 rad/s
  (gentle25 measured 0.27-0.31 rad/s in turns);
* torque_hinge: mean over joints of max(0, ratio - 0.5) / 0.5 (0 at <= 50 % of the rating, 1 at 100 %), weight -2.0
  = the weight of track_lin;
* peak90: 1 if any joint went over 90 % of its rating during the policy step (the eval's "> 90 % steps"), weight -1.0;
* yaw kernel 0.005 (rad/s)^2 instead of 0.02: 0.07 rad/s of drift earns 0.38, not 0.78;
* fidget: mean(action^2) of the residual while the command is zero, weight -1.0;
* the "commanded but still" thresholds scale with the command range (0.5 x the limit).
These three new penalties are NOT ramped in (the ramp hid v5's torque terms early on).
"""
from __future__ import annotations

import numpy as np

from reward_v5 import SIG_LIN

SIG_YAW6 = 0.005                                        # (rad/s)^2
WZ_LIM6 = 0.3                                           # rad/s
CAP_FRACTION = 0.9
W6_EXTRA = dict(torque_hinge=-2.0, peak90=-1.0, fidget=-1.0)


def cmd_limits(speed_capacity: float):
    """(vx, vy, wz) limits for v6 commands from the base crawl's speed capacity (m/s)."""
    v = CAP_FRACTION * float(speed_capacity)
    return np.array([v, v, WZ_LIM6])


def tracking_terms6(cycle_mean, cmd, lim):
    """(track_lin, track_yaw, still) with the tight yaw kernel and range-scaled 'still' thresholds."""
    m, c, lim = np.asarray(cycle_mean, float), np.asarray(cmd, float), np.asarray(lim, float)
    track_lin = float(np.exp(-np.sum((m[:2] - c[:2]) ** 2) / SIG_LIN))
    track_yaw = float(np.exp(-(m[2] - c[2]) ** 2 / SIG_YAW6))
    lin_still = np.linalg.norm(c[:2]) > 0.5 * lim[0] and np.linalg.norm(m[:2]) < 0.2 * lim[0]
    yaw_still = abs(c[2]) > 0.5 * lim[2] and abs(m[2]) < 0.2 * lim[2]
    return track_lin, track_yaw, float(lin_still or yaw_still)


def torque_hinge(ratio):
    """Mean over joints of max(0, |tau| / rating - 0.5) / 0.5: 0 below 50 % of the rating, 1 at 100 %."""
    r = np.asarray(ratio, float)
    return float(np.mean(np.maximum(0.0, r - 0.5) / 0.5))


def peak90(step_max_ratio):
    """1.0 if any joint exceeded 90 % of its rating during the step."""
    return float(np.any(np.asarray(step_max_ratio, float) > 0.9))


def fidget(action, moving: bool):
    """Residual magnitude while the command is zero (the scripted crawl alone stands perfectly still)."""
    return 0.0 if moving else float(np.mean(np.asarray(action, float) ** 2))
