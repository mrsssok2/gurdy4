"""Reward v7 pieces (rl/reward_v7.py, design docs/rl_v7_reward.md). Host only, numpy; no MuJoCo, no training."""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))

import reward_v7 as R  # noqa: E402

CAP = {"forward": 0.056, "backward": 0.045, "left": 0.04, "right": 0.04, "turn_left": 0.3, "turn_right": 0.3}


def test_norm_cycle_error_is_evals_formula():
    # eval.py / v7_verdict: v_err / max(|v_cmd|, 0.05) + wz_err / max(|wz_cmd|, 0.2)
    assert R.norm_cycle_error((0.10, 0.0, 0.0), (0.10, 0.0, 0.0)) == pytest.approx(0.0)
    assert R.norm_cycle_error((0.05, 0.0, 0.0), (0.10, 0.0, 0.0)) == pytest.approx(0.5)
    assert R.norm_cycle_error((0.0, 0.0, 0.1), (0.0, 0.0, 0.0)) == pytest.approx(0.1 / 0.2)       # stand: floors
    assert R.norm_cycle_error((0.01, 0.0, 0.0), (0.0, 0.0, 0.0)) == pytest.approx(0.01 / 0.05)
    assert R.norm_cycle_error((0.0, 0.0, 0.2), (0.0, 0.0, 0.4)) == pytest.approx(0.5)


def test_beat_base_pays_only_for_real_gains():
    assert R.beat_base(0.8, 0.8) == 0.0                     # the crawl alone (zero residual) earns nothing
    assert R.beat_base(0.6, 0.8) == pytest.approx(0.2)
    assert R.beat_base(1.0, 0.8) == pytest.approx(-0.2)
    assert R.beat_base(0.0, 5.0) == R.BEAT_CLIP and R.beat_base(9.0, 0.0) == -R.BEAT_CLIP


def test_peak_graded_has_gradient_where_peak90_had_none():
    assert R.peak_graded([0.5, 0.79, 0.8]) == 0.0
    assert R.peak_graded([1.0, 1.0, 1.0]) == pytest.approx(1.0)
    assert R.peak_graded([1.3]) == pytest.approx(1.0)                                            # capped
    vals = [R.peak_graded([r]) for r in (0.82, 0.86, 0.92, 0.98)]
    assert vals == sorted(vals) and len(set(vals)) == 4                                         # strictly graded


def test_mask_residual_at_zero_command():
    a = np.array([0.3, -0.2, 0.1])
    assert np.all(R.mask_residual(a, (0, 0, 0)) == 0)
    assert np.all(R.mask_residual(a, (0.05, 0, 0)) == a)


def test_step_reward_weights_and_zero_residual_baseline():
    # the crawl alone: beat_base 0, no residual cost; only the torque / peak terms of the crawl remain
    assert R.step_reward({"beat_base": 0.0, "residual_cost": 0.0}) == 0.0
    r = R.step_reward({"beat_base": 0.2, "torque_hinge": 0.1, "peak_graded": 0.5, "residual_cost": 0.04})
    assert r == pytest.approx(4.0 * 0.2 - 2.0 * 0.1 - 1.0 * 0.5 - 0.5 * 0.04)
    assert R.step_reward({"fall": 1.0}) == -10.0
    # a residual that buys 0.05 of error but costs a 0.6-rms action is NOT worth it
    assert R.step_reward({"beat_base": 0.05, "residual_cost": 0.36 * 2}) < 0


def test_direction_sampler_is_even_and_inside_capacity():
    s = R.DirectionSampler(CAP, seed=3)
    counts = {d: 0 for d in R.DIRECTIONS}
    for _ in range(7000):
        d, c = s.sample()
        counts[d] += 1
        if d == "stand":
            assert np.all(c == 0)
        else:
            mag = abs(c[2]) if d.startswith("turn") else float(np.hypot(c[0], c[1]))
            assert 0 < mag <= 0.9 * CAP[d] + 1e-12
    assert min(counts.values()) > 850 and max(counts.values()) < 1150                          # ~1000 each
    with pytest.raises(ValueError):
        R.DirectionSampler({"forward": 0.05})


def test_scenario_guard_blocks_v6s_trade():
    base = {"forward 0.10": 0.811, "forward 0.15": 0.801, "backward": 0.726, "sideways": 0.874, "turn": 1.568,
            "stand": 0.002}
    v6 = {"forward 0.10": 0.755, "forward 0.15": 0.772, "backward": 0.905, "sideways": 1.095, "turn": 1.536,
          "stand": 0.075}                                   # docs/results/2026-11-28g_rl_v6_dev1.md
    g = R.scenario_guard(v6, base)
    assert not g["pass"] and set(g["worse"]) == {"backward", "sideways", "stand"}
    good = {k: v * 0.95 for k, v in base.items()}
    assert R.scenario_guard(good, base)["pass"]
    tradeoff = dict(good, backward=base["backward"] * 1.2)  # better mean, one direction 20 % worse
    assert not R.scenario_guard(tradeoff, base)["pass"]


def test_direction_of_and_base_err_lookup():
    assert R.direction_of((0, 0, 0)) == "stand" and R.direction_of((0.05, 0, 0)) == "forward"
    assert R.direction_of((-0.04, 0, 0)) == "backward" and R.direction_of((0, -0.03, 0)) == "right"
    assert R.direction_of((0, 0, 0.2)) == "turn_left" and R.direction_of((0, 0, -0.25)) == "turn_right"
    grid = {"err": {"forward": [[0.02, 0.9], [0.04, 0.8]], "turn_left": [[0.1, 1.5], [0.3, 1.2]]}}
    assert R.base_err_lookup(grid, (0.03, 0, 0)) == pytest.approx(0.85)
    assert R.base_err_lookup(grid, (0.01, 0, 0)) == pytest.approx(0.9)                         # clamped
    assert R.base_err_lookup(grid, (0, 0, 0.2)) == pytest.approx(1.35)
    assert R.base_err_lookup(grid, (0, 0, 0)) == 0.0
