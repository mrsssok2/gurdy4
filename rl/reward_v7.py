"""Reward v7 pieces (numpy only; unit-tested on the host without MuJoCo). Design: docs/rl_v7_reward.md.

Why v7 (docs/results/2026-11-28g_rl_v6_dev1.md): v6's training terms all improved while the eval stayed flat and never
beat the scripted gentle25 crawl (best 0.856 vs 0.797). Four reasons in the data:
  1. the reward was not the eval metric (Gaussian kernels on m/s, the eval divides by the command);
  2. the residual traded directions: better forward / turning, worse backward / sideways / standing;
  3. peak90 was a 0/1 indicator that was almost always 1: no gradient;
  4. standing fidgeted (stand error 0.075 vs 0.002 for the crawl alone).
v7 therefore:
  * scores each gait cycle with EXACTLY eval.py's normalised error, and pays only for beating the scripted crawl on the
    same command (`beat_base`), so "do nothing" (zero residual) earns 0, not a large positive reward;
  * samples the six eval directions evenly (`DirectionSampler`), each inside the crawl's capacity for that direction;
  * replaces peak90 with a graded peak term (`peak_graded`: 0 below 80 % of the rating, 1 at 100 %);
  * masks the residual to zero at a zero command (`mask_residual`): standing IS the scripted crawl;
  * keeps v6's torque hinge and adds a small residual-size cost (`residual_cost`), so the residual stays a correction;
  * judges a run with a per-direction guard (`scenario_guard`): a better mean that is worse in any direction by more
    than 10 % does not pass.
"""
from __future__ import annotations

import numpy as np

V_FLOOR, WZ_FLOOR = 0.05, 0.2              # eval.py / v7_verdict.py normalisation floors
W7 = dict(beat_base=4.0, torque_hinge=-2.0, peak_graded=-1.0, residual_cost=-0.5, fall=-10.0)
BEAT_CLIP = 0.5                            # per-cycle improvement counted at most this much (normalised error units)
PEAK_FROM = 0.8                            # graded peak: 0 at <= 80 % of the rating, 1 at 100 %
GUARD_TOL = 0.10                           # a direction may not be worse than the crawl by more than 10 %
DIRECTIONS = ("forward", "backward", "left", "right", "turn_left", "turn_right", "stand")


def norm_cycle_error(cycle_mean, cmd) -> float:
    """eval.py's per-gait-cycle normalised tracking error: |v_xy err| / max(|v_cmd|, 0.05) + |wz err| / max(|wz_cmd|, 0.2)."""
    m, c = np.asarray(cycle_mean, float), np.asarray(cmd, float)
    v_err = float(np.hypot(m[0] - c[0], m[1] - c[1]))
    wz_err = abs(float(m[2] - c[2]))
    return v_err / max(float(np.hypot(c[0], c[1])), V_FLOOR) + wz_err / max(abs(float(c[2])), WZ_FLOOR)


def beat_base(err: float, base_err: float) -> float:
    """Reward for beating the scripted crawl on the same command: (base - err), clipped to [-BEAT_CLIP, BEAT_CLIP].
    0 when equal (a zero residual earns nothing), negative when worse: the policy is paid only for real gains."""
    return float(np.clip(base_err - err, -BEAT_CLIP, BEAT_CLIP))


def peak_graded(step_max_ratio) -> float:
    """Mean over joints of max(0, ratio - 0.8) / 0.2, capped at 1: graded where v6's 0/1 peak90 gave no gradient."""
    r = np.asarray(step_max_ratio, float)
    return float(np.mean(np.clip((r - PEAK_FROM) / (1.0 - PEAK_FROM), 0.0, 1.0)))


def mask_residual(action, cmd, eps: float = 1e-6):
    """Zero residual at a zero command: standing is exactly the scripted crawl (stand error 0.002, not 0.075)."""
    a = np.asarray(action, float)
    return np.zeros_like(a) if float(np.max(np.abs(np.asarray(cmd, float)))) < eps else a


def residual_cost(action) -> float:
    """Mean squared residual (the policy's correction on top of the crawl); kept small so it stays a correction."""
    return float(np.mean(np.asarray(action, float) ** 2))


def step_reward(terms: dict) -> float:
    """Weighted sum of the v7 terms (W7); a missing term counts 0."""
    return float(sum(W7[k] * float(terms.get(k, 0.0)) for k in W7))


class DirectionSampler:
    """Commands drawn evenly over the seven eval directions, each at a speed inside the crawl's capacity for that
    direction (capacity: dict direction -> m/s or rad/s, measured on the box from zero-residual rollouts)."""

    def __init__(self, capacity: dict, fraction: float = 0.9, seed: int = 0):
        missing = [d for d in DIRECTIONS if d != "stand" and d not in capacity]
        if missing:
            raise ValueError(f"capacity missing for {missing}")
        self.cap, self.frac = dict(capacity), float(fraction)
        self.rng = np.random.default_rng(seed)

    def sample(self):
        d = DIRECTIONS[int(self.rng.integers(len(DIRECTIONS)))]
        if d == "stand":
            return d, np.zeros(3)
        s = float(self.rng.uniform(0.3, 1.0)) * self.frac * float(self.cap[d])
        vec = {"forward": (s, 0, 0), "backward": (-s, 0, 0), "left": (0, s, 0), "right": (0, -s, 0),
               "turn_left": (0, 0, s), "turn_right": (0, 0, -s)}[d]
        return d, np.array(vec, float)


def scenario_guard(best: dict, base: dict, tol: float = GUARD_TOL) -> dict:
    """Per-direction guard for the verdict: PASS only if the mean error is lower than the crawl's AND no direction is
    worse than the crawl's by more than tol (relative). best / base: scenario -> normalised error."""
    keys = sorted(set(best) & set(base))
    worse = [k for k in keys if best[k] > base[k] * (1.0 + tol) + 1e-9]
    mean_b, mean_c = float(np.mean([best[k] for k in keys])), float(np.mean([base[k] for k in keys]))
    return {"pass": bool(mean_b < mean_c and not worse), "mean_best": mean_b, "mean_base": mean_c, "worse": worse}


def direction_of(cmd) -> str:
    """The eval direction of an axis-aligned command (DirectionSampler / eval.SCENARIOS)."""
    c = np.asarray(cmd, float)
    if float(np.max(np.abs(c))) < 1e-9:
        return "stand"
    i = int(np.argmax(np.abs(c) / np.array([1.0, 1.0, 5.0])))          # turn rates are ~5x the speeds
    return [("forward", "backward"), ("left", "right"), ("turn_left", "turn_right")][i][0 if c[i] > 0 else 1]


def base_err_lookup(grid: dict, cmd) -> float:
    """The scripted crawl's normalised cycle error for this command: linear in the command size between the measured
    grid points of its direction (clamped at the ends). grid: {"err": {direction: [[size, err], ...]}}; stand = 0."""
    d = direction_of(cmd)
    if d == "stand":
        return 0.0
    c = np.asarray(cmd, float)
    size = abs(float(c[2])) if d.startswith("turn") else float(np.hypot(c[0], c[1]))
    pts = sorted(grid["err"][d])
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return float(np.interp(size, xs, ys))
