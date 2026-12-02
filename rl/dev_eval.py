"""Re-scoped DEV gait eval (user decision 2026-12-02, docs/rl_v7_reward.md): one scenario per direction at
GRID_FRACTION of the scripted gentle25 crawl's MEASURED capacity (rl/v7_grid.py -> v7_base_grid.json), plus standing.
Why: the old eval asked 0.10-0.15 m/s forward, 0.08 sideways and 0.4 rad/s, beyond gentle25's capacity (0.039-0.063 m/s,
0.26-0.29 rad/s); training a residual there stretches the gait and blows the torque budget (v5). The yardstick becomes
what the crawl can physically do. Numpy only."""
from __future__ import annotations

GRID_FRACTION = 0.8
_VEC = {"forward": (1, 0, 0), "backward": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0),
        "turn_left": (0, 0, 1), "turn_right": (0, 0, -1)}


def grid_scenarios(grid: dict, seconds: float = 15.0) -> list:
    """[(name, (vx, vy, wz), seconds)] for the 6 directions at GRID_FRACTION x capacity, then standing."""
    out = []
    for d, v in _VEC.items():
        s = GRID_FRACTION * float(grid["capacity"][d])
        unit = "rad/s" if d.startswith("turn") else "m/s"
        out.append((f"{d} {s:.3f} {unit}", tuple(float(x) * s for x in v), seconds))
    out.append(("stand (zero command)", (0.0, 0.0, 0.0), seconds))
    return out
