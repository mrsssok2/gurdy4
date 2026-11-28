"""Belly claw logic (pure Python): open / close / hold with a grip-force limit and the "object secured" check that gates
a takeoff (design.md 4). Flag `claw_controller` (off: every command is refused).

The claw talks to a PLANT with three readings and one command, so the same logic runs on the mock below, the numpy
mission backend and Gazebo (fingers = position-controlled prismatic joints whose effort limit is the force limit;
force estimate = position error x gain, clipped):
    plant.opening() -> m between the pads     plant.force() -> N squeeze estimate     plant.object_seen() -> bool
    plant.command(target_opening_m, max_force_n)

States: open, opening, closing, holding, empty (closed on nothing), lost (slipped out while holding), fault (timeout).
SECURED = holding: the fingers stalled BEFORE fully closed, the squeeze is >= min_hold_force_n, the down camera sees
the object (if required), all for secure_hold_s. The force command never exceeds min(force_limit_n, the servo
rating robot.yaml claw.grip_force_n). Opening / releasing a held object is refused unless the robot stands on 4
feet with the motors disarmed: nothing is ever dropped in flight.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ClawResult:
    ok: bool
    reason: str = ""

    def __bool__(self):
        return self.ok


class Claw:
    CLOSE_TIMEOUT_S = 4.0
    OPEN_TIMEOUT_S = 3.0

    def __init__(self, plant, modes_cfg: dict, robot_cfg: dict, flags: dict):
        self.plant, self.flags = plant, flags
        c = modes_cfg["claw"]
        self.c = c
        self.max_opening = robot_cfg["claw"]["max_opening"]
        self.force_limit = min(c["force_limit_n"], robot_cfg["claw"]["grip_force_n"])
        self.state = "open"
        self.secured = False
        self.events: list = []
        self._t = 0.0
        self._t_state = 0.0
        self._hold_t = 0.0
        self._low_f_t = 0.0
        self._last_open = None
        self.hold_opening = None
        self.max_force_cmd = 0.0             # largest force ever commanded (test: never above the limit)

    def _go(self, st, why=""):
        self.events.append((round(self._t, 3), st, why))
        self.state, self._t_state = st, self._t
        if st != "holding":
            self.secured = False

    def _cmd(self, target, force):
        f = min(force, self.force_limit)
        self.max_force_cmd = max(self.max_force_cmd, f)
        self.plant.command(target, f)

    # ------------------------------------------------------------------ requests
    def close(self) -> ClawResult:
        if not self.flags.get("claw_controller"):
            return ClawResult(False, "the claw controller is switched off")
        if self.state in ("holding", "closing"):
            return ClawResult(True)
        self._hold_t = 0.0
        self._go("closing")
        return ClawResult(True)

    def _ground_disarmed(self, s):
        return s is not None and s.feet_contact >= 4 and not s.armed and s.z <= 0.01

    def open(self, robot_state=None) -> ClawResult:
        if not self.flags.get("claw_controller"):
            return ClawResult(False, "the claw controller is switched off")
        if self.state in ("holding", "closing", "lost") and not self._ground_disarmed(robot_state):
            return ClawResult(False, "never open the claw with an object unless standing on the ground, motors off")
        self._go("opening")
        return ClawResult(True)

    def release(self, robot_state) -> ClawResult:
        return self.open(robot_state)

    # ------------------------------------------------------------------ loop
    def update(self, dt):
        self._t += dt
        o, f, seen = self.plant.opening(), self.plant.force(), self.plant.object_seen()
        speed = abs(o - self._last_open) / dt if self._last_open is not None and dt > 0 else 1.0
        self._last_open = o
        c = self.c
        st = self.state
        if st == "opening":
            self._cmd(self.max_opening, self.force_limit)
            if o >= self.max_opening - 0.001:
                self._go("open")
            elif self._t - self._t_state > self.OPEN_TIMEOUT_S:
                self._go("fault", "did not open")
        elif st == "open":
            self._cmd(self.max_opening, self.force_limit)
        elif st == "closing":
            self._cmd(0.0, self.force_limit)
            if o <= c["closed_empty_m"]:
                self._go("empty", "closed on nothing")
            elif speed < c["stall_mps"] and f >= c["min_hold_force_n"] and (seen or not c["require_camera"]):
                self._hold_t += dt
                if self._hold_t >= c["secure_hold_s"]:
                    self.hold_opening = o
                    self._go("holding", f"secured at {o * 1000:.0f} mm, {f:.1f} N")
                    self.secured = True
            else:
                self._hold_t = 0.0
            if self.state == "closing" and self._t - self._t_state > self.CLOSE_TIMEOUT_S:
                self._go("fault", "close timeout (stalled without enough force, or object not seen)")
        elif st == "holding":
            self._cmd(0.0, self.force_limit)
            # geometric slip (the opening shrinks by slip_m, or closes fully): lost at once. A force reading below half the
            # hold force must PERSIST for slip_confirm_s: one low sample is estimator noise (Gazebo run 14:25: a
            # 0.4 mm finger settle while the box was lifted read 0 N for one sample and failed the mission).
            self._low_f_t = self._low_f_t + dt if f < 0.5 * c["min_hold_force_n"] else 0.0
            if (o < self.hold_opening - c["slip_m"] or o <= c["closed_empty_m"]
                    or self._low_f_t >= c.get("slip_confirm_s", 0.15)):
                self._go("lost", f"slipped: {o * 1000:.0f} mm, {f:.1f} N")
        elif st in ("empty", "lost", "fault"):
            self._cmd(o, self.force_limit)          # hold where it is until told to open


class MockClawPlant:
    """Two pads closing at a limited speed on an object of width w (pad stiffness k); squeeze = k x compression, the
    servo stalls at the commanded force. The object can only be gripped if reach_ok() (crouched, centred over it)."""

    def __init__(self, max_opening=0.09, speed=0.03, k=2000.0, reach_ok=lambda: True):
        self.o = max_opening
        self.speed = speed
        self.k = k
        self.target, self.fmax = max_opening, 0.0
        self.obj_w: float | None = None
        self.reach_ok = reach_ok
        self.in_grip = False
        self.max_force_seen = 0.0

    def place_object(self, width_m):
        self.obj_w = width_m

    def remove_object(self):
        self.obj_w = None
        self.in_grip = False

    def command(self, target, max_force):
        self.target, self.fmax = target, max_force

    def step(self, dt):
        w = self.obj_w if (self.obj_w is not None and (self.in_grip or self.reach_ok())) else None
        if self.target > self.o:
            self.o = min(self.target, self.o + self.speed * dt)
            if w is not None and self.o > w:
                self.in_grip = False
            return
        nxt = max(self.target, self.o - self.speed * dt)
        if w is not None and nxt < w:
            stop = w - self.fmax / self.k                # pads compress until the servo's force limit
            nxt = max(nxt, stop)
            self.in_grip = True
        self.o = nxt

    def opening(self):
        return self.o

    def force(self):
        w = self.obj_w if self.in_grip else None
        f = self.k * (w - self.o) if w is not None and self.o < w else 0.0
        self.max_force_seen = max(self.max_force_seen, f)
        return f

    def object_seen(self):
        return self.obj_w is not None and (self.in_grip or self.reach_ok())
