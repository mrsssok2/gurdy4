"""Reward v6 (rl/reward_v6.py), host-side without MuJoCo. The fixes come from the Colab v5 session-1 diagnosis
(docs/results/2026-11-28f_colab_v5_s1_eval.md)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))

from crawl import PRESETS, Crawl, geometry_from_urdf  # noqa: E402
from reward_v6 import (SIG_YAW6, W6_EXTRA, cmd_limits, fidget, peak90, torque_hinge,  # noqa: E402
                       tracking_terms6)


def test_command_range_is_what_gentle25_can_do():
    c = Crawl(None, preset="gentle25", geometry=geometry_from_urdf())
    lim = cmd_limits(c.speed_capacity())
    assert lim[0] == pytest.approx(0.9 * 0.05 / (0.75 * 1.2)) and lim[0] <= 0.051 and lim[2] == 0.3
    assert lim[0] < 0.15 / 2                                           # v5 sampled up to 0.15 m/s (half >= 0.075)


def test_torque_hinge_zero_below_half_rating_and_one_at_full():
    assert torque_hinge([0.2, 0.5, 0.49]) == 0.0
    assert torque_hinge([1.0, 1.0]) == pytest.approx(1.0)
    assert torque_hinge([0.75, 0.25]) == pytest.approx(0.25)


def test_hinge_weight_matches_tracking_and_new_terms_are_not_ramped():
    src = (ROOT / "rl/walk_env.py").read_text()
    assert W6_EXTRA["torque_hinge"] == -2.0 and W6_EXTRA["peak90"] == -1.0 and W6_EXTRA["fidget"] == -1.0
    ramped = src.split("PENALTIES = ", 1)[1].split("\n", 1)[0]
    assert not any(k in ramped for k in W6_EXTRA)
    assert "W3 = dict(W2, track_lin=2.0" in src                        # track_lin weight 2.0 = |torque_hinge|


def test_peak90_is_the_eval_metric():
    assert peak90([0.5, 0.91, 0.2]) == 1.0 and peak90([0.9, 0.89]) == 0.0


def test_yaw_drift_is_punished_harder():
    lim = cmd_limits(0.0556)
    _, yaw, _ = tracking_terms6([0.04, 0.0, 0.07], [0.04, 0.0, 0.0], lim)
    assert yaw == pytest.approx(math.exp(-0.07 ** 2 / SIG_YAW6)) and yaw < 0.4      # v5 kernel: 0.78
    lin, yaw, still = tracking_terms6([0.045, 0.0, 0.0], [0.045, 0.0, 0.0], lim)
    assert lin == 1.0 and yaw == 1.0 and still == 0.0


def test_still_thresholds_scale_with_the_range():
    lim = cmd_limits(0.0556)
    assert tracking_terms6([0.0, 0.0, 0.0], [0.045, 0.0, 0.0], lim)[2] == 1.0       # v5: 0.045 < 0.05 never "still"
    assert tracking_terms6([0.0, 0.0, 0.0], [0.0, 0.0, 0.25], lim)[2] == 1.0


def test_fidget_only_at_zero_command():
    a = np.full(12, 0.5)
    assert fidget(a, moving=False) == pytest.approx(0.25) and fidget(a, moving=True) == 0.0


def test_env_wiring():
    src = (ROOT / "rl/walk_env.py").read_text()
    for need in ('if reward == "v6":', "cmd_limits(self.crawl.speed_capacity())", "tracking_terms6(cm, cv, self.cmd_lim)",
                 'terms["torque_hinge"] = hinge', 'terms["peak90"] = peak90(step_max)', 'terms["fidget"] = fidget(a, moving)',
                 "* self.cmd_lim[ax]"):
        assert need in src, need


def test_dev_run_script():
    s = "\n".join(l.split("#", 1)[0] for l in (ROOT / "scripts/rl_dev_run.sh").read_text().splitlines())
    assert s.index("gurdy4_gpu_lock") < s.index("docker run") and "--reward v6" in s and "--crawl gentle25" in s
    assert "--pick --exports" in s and "--max-minutes" in s and "--smoke" in s and "DEADLINE_UTC" in s
