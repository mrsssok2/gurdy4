"""Flag sim_dt (default off): the mission loop passes the MEASURED sim interval to the logic instead of the nominal
0.05 s. Replays the sim clock of the GUI viewing run 2026-11-30 12:05 (results/viewing_only/claw_20261130_120539):
1270 loop ticks, median 50 ms of sim per tick, three long ticks (140 / 430 / 250 ms), clocks +1.66 s (+2.6 %) apart
(INC-2026-11-30-01). Offline only; NOT RUN in Gazebo."""
import csv
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "ros2_ws/src/gurdy4_flight", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_modes", ROOT,
          ROOT / "ros2_ws/src/gurdy4_flight/test"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

CLOCK = ROOT / "tests/data/view_run_20261130_120539_clock.csv"


def _sim_steps():
    s = [float(r["sim_t"]) for r in csv.DictReader(open(CLOCK))]
    return [b - a for a, b in zip(s, s[1:])]


def test_the_viewing_run_clock_had_long_ticks():
    st = _sim_steps()
    assert len(st) == 1269 and sorted(st)[len(st) // 2] == pytest.approx(0.05, abs=1e-6)
    long_ = sorted(round(x, 3) for x in st if x > 0.06)
    assert long_ == [0.14, 0.25, 0.43]
    assert sum(st) - 0.05 * len(st) == pytest.approx(1.66, abs=0.02)


def _robot_on_the_replayed_clock(sim_dt):
    from test_ros_robot_logic import CFG, RCFG, FakeSession
    from gurdy4_flight.ros_robot import RosRobot
    from gurdy4_modes.config import load_all
    from gurdy4_modes.mock import MockWorld
    _, flags, _ = load_all(flight_enabled=True, sim_dt=sim_dt)
    steps = iter(_sim_steps())
    s = FakeSession()
    s.wait = lambda dt: setattr(s, "t", s.t + next(steps))     # the sim clock of the viewing run, tick by tick
    return s, RosRobot(s, CFG, flags, RCFG, MockWorld(), (0.0, 0.0))


@pytest.mark.parametrize("sim_dt", (False, True))
def test_the_logic_clock_follows_sim_only_with_the_flag(sim_dt):
    s, r = _robot_on_the_replayed_clock(sim_dt)
    t0, logic = s.t, 0.0
    seen = []
    for _ in range(1269):
        r.step(0.05)
        logic += r.last_dt
        seen.append(r.last_dt)
    sim = s.t - t0
    if sim_dt:
        assert logic == pytest.approx(sim, abs=1e-9) and max(seen) == pytest.approx(0.43, abs=1e-6)
    else:                                                       # the old behaviour: 1.66 s behind, every tick 0.05
        assert set(seen) == {0.05} and sim - logic == pytest.approx(1.66, abs=0.02)


def test_claw_stall_check_reads_a_slow_settle_correctly_only_with_the_measured_interval():
    """The claw's stall test is opening rate < stall_mps (2 mm/s). The viewing run's fingers settled at ~0.2 mm/s
    (0.01 mm per 50 ms after contact). Over a 430 ms tick the nominal interval reads that 8.6x too fast; a settle of
    0.3 mm/s then looks like 2.6 mm/s ("moving": the secure timer restarts), the measured interval reads 0.3 mm/s."""
    from gurdy4_modes.config import load_all
    from gurdy4_walk.claw import Claw
    cfg, flags, rcfg = load_all(claw_controller=True)

    class Plant:
        o, f = 0.0502, 5.0
        def command(self, *a): pass
        def opening(self): return self.o
        def force(self): return self.f
        def object_seen(self): return True

    def secured_after(dt_logic):
        p = Plant()
        c = Claw(p, cfg, rcfg, flags)
        c.close()
        c.update(0.05)
        hold = 0.0
        for _ in range(8):                      # 8 ticks of 430 ms of sim: 3.4 s of a 0.3 mm/s settle
            p.o -= 0.0003 * 0.43
            c.update(dt_logic)
            if c.state == "holding":
                return True
        return False
    assert cfg["claw"]["stall_mps"] == 0.002
    assert not secured_after(0.05)              # nominal: never stalled, never secured
    assert secured_after(0.43)                  # measured: stalled, secured after secure_hold_s


def test_flag_default_off_and_drive_passes_the_robots_interval():
    import yaml
    from types import SimpleNamespace
    from gurdy4_flight.mission_runs import drive
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["sim_dt"] is False
    got = []
    robot = SimpleNamespace(step=lambda dt: None, last_dt=0.43)
    mm = SimpleNamespace(tick=lambda dt: got.append(("mm", dt)), mode=None)
    mission = SimpleNamespace(start=lambda: None, tick=lambda dt: got.append(("mission", dt)), finished=False,
                              status="running")
    rec = SimpleNamespace(sample=lambda dt: got.append(("rec", dt)))
    drive(robot, mm, mission, rec, seconds=1.0)
    assert got[:3] == [("mm", 0.43), ("mission", 0.43), ("rec", 0.43)]
    assert len(got) == 3 * 3                     # 1.0 s budget of measured sim = 3 ticks of 0.43 s (was 20 ticks)


def test_summary_run_flags_include_the_flags_on_in_the_file(tmp_path):
    from gurdy4_flight.mission_runs import effective_run_flags
    f = tmp_path / "flags.yaml"
    f.write_text("claw_palm_stop: true\nsim_dt: false\nclaw_coupled: false\n")
    assert effective_run_flags({"claw_coupled": True}, f) == ["claw_coupled", "claw_palm_stop"]
    assert effective_run_flags(["leg_step_sequence"], f) == ["claw_palm_stop", "leg_step_sequence"]
    assert "effective_run_flags(extra)" in (ROOT / "scripts/mission_test.py").read_text()
