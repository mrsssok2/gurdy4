"""Grasp VLA held-out suite loader (docs/vla_grasp_heldout_format.md). check(path) -> (n cases, [error lines]); every
error line names only the case id and the field (never case values), so the suite can be checked without being read."""
from __future__ import annotations

import math
from pathlib import Path

import yaml

KEYS = {"id", "box_xy", "box_yaw_deg", "land_offset", "note"}
X, Y, YAW, OFF = (0.8, 2.2), (-0.8, 0.8), 8.0, 0.020


def _pair(v):
    return isinstance(v, (list, tuple)) and len(v) == 2 and all(isinstance(x, (int, float)) for x in v)


def check(path) -> tuple:
    d = yaml.safe_load(Path(path).read_text())
    cases = (d or {}).get("cases") if isinstance(d, dict) else None
    if not isinstance(cases, list):
        return 0, ["file: no 'cases' list"]
    errs, seen = [], set()
    for i, c in enumerate(cases, 1):
        cid = c.get("id") if isinstance(c, dict) else None
        tag = str(cid) if cid else f"case {i}"
        if not isinstance(c, dict):
            errs.append(f"{tag}: not a mapping")
            continue
        if not cid:
            errs.append(f"{tag}: missing id")
        elif cid in seen:
            errs.append(f"{tag}: duplicate id")
        seen.add(cid)
        for k in sorted(set(c) - KEYS):
            errs.append(f"{tag}: unknown key {k}")
        xy, yaw, off = c.get("box_xy"), c.get("box_yaw_deg"), c.get("land_offset")
        if not _pair(xy) or not (X[0] <= xy[0] <= X[1] and Y[0] <= xy[1] <= Y[1]):
            errs.append(f"{tag}: box_xy missing or outside x {X[0]}..{X[1]}, y {Y[0]}..{Y[1]}")
        if not isinstance(yaw, (int, float)) or abs(yaw) > YAW:
            errs.append(f"{tag}: box_yaw_deg missing or outside -{YAW:g}..{YAW:g}")
        if not _pair(off) or math.hypot(*off) > OFF + 1e-9:
            errs.append(f"{tag}: land_offset missing or radius over {OFF} m")
    return len(cases), errs


if __name__ == "__main__":
    import sys
    n, e = check(sys.argv[1])
    print("\n".join(e) if e else f"OK ({n} cases)")
    sys.exit(1 if e else 0)
