"""INC-2026-11-29-01: the walk check's tilt was graded from the IN-AIR maximum only, so a walk (never airborne) always
scored 0 deg (Gazebo walk check 2026-11-29: graded 0 deg, real 5.4 deg from the trace). Now the ground maximum is
recorded too and the walk check grades max(air, ground) against the SAME 15 deg threshold."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk", ROOT):
    sys.path.insert(0, str(p))

from gurdy4_flight.mission_runs import load_tests, offline_backend, run_walk  # noqa: E402


def _tilted_backend(roll_deg):
    def mk(cfg, flags, rcfg, world, start_xy, obj=None):
        r = offline_backend(cfg, flags, rcfg, world, start_xy, obj)
        state0 = r.state

        def state():
            s = state0()
            if s.feet_contact > 0 and s.leg_pose:                 # on the ground: report a tilted body
                s.roll = math.radians(roll_deg)
            return s
        r.state = state
        return r
    return mk


def test_threshold_unchanged():
    assert load_tests()["walk_check"]["pass"]["tilt_max_deg"] == 15.0


def test_a_tilted_walk_now_fails_the_tilt_check():
    res = run_walk(_tilted_backend(20.0))
    c = res["episodes"]["walk"]["checks"]["tilt_max_deg"]
    assert not c["ok"] and c["value"] >= 19.9 and c["threshold"] == 15.0


def test_a_level_walk_still_passes_and_reports_its_real_tilt():
    res = run_walk(_tilted_backend(5.0))
    c = res["episodes"]["walk"]["checks"]["tilt_max_deg"]
    assert c["ok"] and abs(c["value"] - 5.0) < 0.2
