"""INC-2026-12-05-01: with leg_step_sequence (legs re-placed one at a time after a touchdown), a takeoff asked right
after a landing failed: WaitStable kept its fixed 5 s timeout while the stance took longer (the Legs step already
extends its timeout for the sequence). Offline numpy robot, the web host's brain stack."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_web.host import WebHost  # noqa: E402


def test_takeoff_right_after_a_landing_with_the_leg_sequence():
    F = {k: True for k in "leg_step_sequence claw_coupled claw_recentre brain_ground_backend".split()}
    h = WebHost(F, realtime=False)
    h.say("fly to the blue barrel")
    h.say("yes")
    for _ in range(80):
        h.run(2.0)
        s = h.state()
        if s["t"] > 20 and s["mode"] == "standing" and not s["busy"]:
            break
    h.say("take off")
    zmax = 0.0
    for _ in range(30):
        h.run(2.0)
        zmax = max(zmax, h.state()["z"])
    assert zmax > 0.3, [m["text"] for m in list(h.chat)[-3:]]


def test_waitstable_timeout_follows_the_leg_sequence():
    from types import SimpleNamespace
    from gurdy4_modes.missions import WaitStable
    mm = SimpleNamespace(flags={"leg_step_sequence": True}, leg_timeout_s=lambda: 18.0, stop=lambda: None)
    w = WaitStable()
    w.start(SimpleNamespace(mm=mm))
    assert w.timeout_s >= 19.0
    w2 = WaitStable()
    w2.start(SimpleNamespace(mm=SimpleNamespace(flags={}, stop=lambda: None)))
    assert w2.timeout_s == 5.0
