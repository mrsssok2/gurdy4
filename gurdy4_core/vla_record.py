"""Belly-claw grasp VLA demos (flag vla_grasp, off): episode plans, the episode writer, sim-time rows, the smoke verdict.
Pattern copied from Gurdy 3.0 gurdy_core.demo_recorder (read-only reference). Grasp phase ONLY: after the land-over
(re-centre + lower to the palm + close + lift); flight and every safety rule stay classical.

  row:    t (SIM s), state (4) = claw-to-object offset in the body frame ex, ey (m; the robot's own estimate), yaw error to
          the object (rad), claw opening (m); action (5) = commanded body shift dx, dy, dyaw (m, m, rad; 0 between shifts),
          grip command (1 close / 0 open), lift command (1 while the legs raise the body with the object); belly image.
  meta:   plan (seed, box pose, landing offset), instruction, record_hz, outcome / success (simulator ground truth)."""
from __future__ import annotations

import json
import math
import random
from pathlib import Path

SEED_MAX = 10000                    # demo seeds are < 10000; held-out placements never come from a seed
# The scripted TEACHER's envelope (INC-2026-12-03-13, Gazebo dev check 1/10): the re-centre squares the body to the box
# with every foot planted, so the box yaw and the landing offset are bounded by the hip-yaw joints. The one Gazebo success
# had yaw -6.4 deg / 13 mm; every hip-yaw failure had a larger yaw; vla_demos.teacher_feasible filters the rest.
OFFSET_MAX = 0.015                  # m, landing offset RADIUS (the land-over check allows 0.03)
YAW_MAX = math.radians(5.0)         # box yaw
BOX_AREA = (1.0, 2.0, -0.6, 0.6)    # x0, x1, y0, y1 of the box spawn (empty floor; held-out uses its own placements)
RECORD_HZ = 10.0
INSTRUCTION = "pick up the box under you"


def episode_plan(seed: int) -> dict:
    if not 0 <= int(seed) < SEED_MAX:
        raise ValueError(f"demo seeds are 0..{SEED_MAX - 1} (held-out placements are not seeded)")
    g = random.Random(int(seed))
    return {"plan_seed": int(seed),
            "box_x": round(g.uniform(BOX_AREA[0], BOX_AREA[1]), 3), "box_y": round(g.uniform(BOX_AREA[2], BOX_AREA[3]), 3),
            "box_yaw": round(g.uniform(-YAW_MAX, YAW_MAX), 4),
            **_offset(g)}


def _offset(g) -> dict:
    r, a = OFFSET_MAX * math.sqrt(g.random()), g.uniform(-math.pi, math.pi)
    return {"land_dx": round(r * math.cos(a), 4), "land_dy": round(r * math.sin(a), 4)}


def row_due(t_sim: float, last_t: float | None, hz: float) -> bool:
    """A row when SIM time advanced by 1 / hz (Gurdy 3.0 INC-20261202-06: a wall timer over-sampled at RTF < 1)."""
    return last_t is None or t_sim - last_t >= 1.0 / hz - 1e-6


class EpisodeWriter:
    def __init__(self, root, index: int, meta: dict, encode=None):
        self.dir = Path(root) / f"{index:05d}_seed{meta.get('plan_seed', 'x')}"
        (self.dir / "belly").mkdir(parents=True, exist_ok=True)
        self.meta = {"record_hz": RECORD_HZ, "instruction": INSTRUCTION, **meta}
        self.n = 0
        self._steps = open(self.dir / "steps.jsonl", "w")
        if encode is None:
            from gurdy4_modes.landing_witness import png_bytes as encode
        self.encode = encode
        self.closed = False

    def add(self, t, state, action, belly_rgb=None):
        if self.closed:
            return
        img = None
        if belly_rgb is not None:
            img = f"belly/{self.n:05d}.png"
            (self.dir / img).write_bytes(self.encode(belly_rgb))
        row = {"k": self.n, "t": round(float(t), 3), "state": [round(float(v), 5) for v in state],
               "action": [round(float(v), 5) for v in action], "belly": img}
        self._steps.write(json.dumps(row) + "\n")
        self.n += 1

    def close(self, result: dict):
        if self.closed:
            return
        self._steps.close()
        out = result.get("outcome")
        self.meta.update({"outcome": out, "success": out == "success", "frames": self.n,
                          "detail": result.get("detail"), "time_s": result.get("time_s")})
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=1, default=float))
        self.closed = True


# ------------------------------------------------------------------ smoke verdict (fixed 2026-12-03, before any smoke run)
SMOKE_MIN_EPISODES = 8              # of 10 tries: meta.json and >= 10 frames
SMOKE_MIN_SUCCESS = 6               # by simulator ground truth
SMOKE_MIN_FRAME_FILL = 0.9          # share of rows with a belly image
SMOKE_MAX_ERRORS = 2


def smoke_verdict(root) -> dict:
    eps, succ, errs, fills = 0, 0, 0, []
    for m in sorted(Path(root).glob("*/meta.json")):
        meta = json.loads(m.read_text())
        rows = [json.loads(x) for x in (m.parent / "steps.jsonl").read_text().splitlines() if x.strip()]
        errs += meta.get("outcome") == "error"
        if len(rows) < 10:
            continue
        eps += 1
        succ += bool(meta.get("success"))
        fills.append(sum(bool(r["belly"]) for r in rows) / len(rows))
    fill = min(fills) if fills else 0.0
    why = [w for w, bad in ((f"episodes {eps} < {SMOKE_MIN_EPISODES}", eps < SMOKE_MIN_EPISODES),
                            (f"successes {succ} < {SMOKE_MIN_SUCCESS}", succ < SMOKE_MIN_SUCCESS),
                            (f"worst frame fill {fill:.2f} < {SMOKE_MIN_FRAME_FILL}", fill < SMOKE_MIN_FRAME_FILL),
                            (f"errors {errs} > {SMOKE_MAX_ERRORS}", errs > SMOKE_MAX_ERRORS)) if bad]
    return {"pass": not why, "episodes": eps, "successes": succ, "errors": errs, "worst_frame_fill": round(fill, 3),
            "why_not": why}
