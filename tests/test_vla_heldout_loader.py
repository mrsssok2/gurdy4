"""Loader for the grasp VLA held-out suite (docs/vla_grasp_heldout_format.md): errors by case id only. Synthetic suites."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gurdy4_core.vla_heldout import check  # noqa: E402


def _w(tmp, body):
    p = tmp / "s.yaml"
    p.write_text("name: t\nauthor: a\nwritten: 2026-12-04\ncases:\n" + body)
    return p


def test_ok_and_errors_by_id_only(tmp_path):
    ok = _w(tmp_path, "  - {id: a1, box_xy: [1.4, -0.2], box_yaw_deg: 4, land_offset: [0.01, -0.008]}\n"
                      "  - {id: a2, box_xy: [0.9, 0.7], box_yaw_deg: -8, land_offset: [0.0, 0.02], note: x}\n")
    n, errs = check(ok)
    assert n == 2 and errs == []
    bad = _w(tmp_path, "  - {id: b1, box_xy: [3.0, 0.0], box_yaw_deg: 4, land_offset: [0.0, 0.0]}\n"
                       "  - {id: b2, box_xy: [1.0, 0.0], box_yaw_deg: 20, land_offset: [0.02, 0.02]}\n"
                       "  - {id: b2, box_xy: [1.0, 0.0], box_yaw_deg: 0, land_offset: [0.0, 0.0], speed: 3}\n"
                       "  - {box_xy: [1.0, 0.0], box_yaw_deg: 0, land_offset: [0.0, 0.0]}\n")
    n, errs = check(bad)
    assert n == 4
    joined = "\n".join(errs)
    assert "b1: box_xy" in joined and "b2: box_yaw_deg" in joined and "b2: land_offset" in joined
    assert "b2: duplicate id" in joined and "b2: unknown key speed" in joined and "case 4: missing id" in joined
    assert all(len(e) < 120 for e in errs)
