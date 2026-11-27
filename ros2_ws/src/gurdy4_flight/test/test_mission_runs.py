"""The Gazebo mission tests' scenario + grader, run on the offline backend: both pass on the nominal model, and the
grader catches a drop in the air and a slow-but-wrong run. A pass here is NOT a Gazebo result."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gurdy4_flight import mission_runs as MR  # noqa: E402

T = MR.load_tests()


def test_thresholds_file_has_every_check():
    assert set(T["mode_switch"]["pass"]) >= {"touchdown_vz_max_mps", "motors_off_in_air", "illegal_transitions"}
    assert T["claw_mission"]["pass"]["grip_force_max_n"] <= 5.0
    assert T["claw_mission"]["object"]["mass_kg"] <= 0.1                     # within the flight payload limit


def test_mode_switch_offline_passes():
    res = MR.run_mode_switch(MR.offline_backend, T)
    assert res["pass"], {k: [c for c, v in e["checks"].items() if not v["ok"]] for k, e in res["episodes"].items()}
    ab = res["episodes"]["abort"]["checks"]
    assert ab["touchdown_vz_max_mps"]["value"] <= 0.3                        # was 0.32 before the slow final phase


def test_claw_offline_passes():
    res = MR.run_claw(MR.offline_backend, T)
    assert res["pass"], [c for c, v in res["episodes"]["claw"]["checks"].items() if not v["ok"]]


def test_grader_catches_a_drop_in_the_air():
    """The object slips out of the claw on the flight back: the grip-lost rule lands the robot, the mission fails and
    the grader reports the drop."""
    state = {}

    def backend(*a, **k):
        r = MR.offline_backend(*a, **k)
        state["r"] = r
        orig = r.step

        def step(dt):
            orig(dt)
            if r.obj and r.obj.held and r.state().z > 0.3 and r.m.p[0] < 1.0:
                r.plant.remove_object()
        r.step = step
        return r
    res = MR.run_claw(backend, T)
    c = res["episodes"]["claw"]["checks"]
    assert not res["pass"] and not c["completed"]["ok"]
    assert c["dropped_in_air"]["value"] > 0 and not c["dropped_in_air"]["ok"]
    assert c["motors_off_in_air"]["ok"]                                        # landed, never a motor cut
    assert any("grip lost" in m or "landing" in m for m in res["episodes"]["claw"]["modes"])
