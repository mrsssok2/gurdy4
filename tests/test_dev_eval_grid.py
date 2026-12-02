"""Re-scoped DEV gait eval (user decision 2026-12-02): commands within what the scripted gentle25 crawl can physically do,
taken from its measured grid (v7_base_grid.json). Training a residual on 0.10-0.15 m/s stretches the gait and blows the
torque budget (v5), so the yardstick is the crawl's own range. Host only, no MuJoCo."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "rl"))

from dev_eval import GRID_FRACTION, grid_scenarios  # noqa: E402

GRID = {"capacity": {"forward": 0.039, "backward": 0.063, "left": 0.057, "right": 0.047, "turn_left": 0.295,
                     "turn_right": 0.260}}


def test_seven_scenarios_one_per_direction_plus_stand():
    sc = grid_scenarios(GRID)
    assert [s[0].split(" ")[0] for s in sc] == ["forward", "backward", "left", "right", "turn_left", "turn_right", "stand"]
    assert all(s[2] == 15.0 for s in sc)


def test_every_command_is_inside_the_crawls_capacity():
    for name, cmd, _ in grid_scenarios(GRID):
        c = np.asarray(cmd)
        d = name.split(" ")[0]
        if d == "stand":
            assert np.all(c == 0)
            continue
        size = abs(c[2]) if d.startswith("turn") else float(np.hypot(c[0], c[1]))
        assert size == GRID_FRACTION * GRID["capacity"][d] and size < GRID["capacity"][d]
    assert 0.5 <= GRID_FRACTION < 1.0
