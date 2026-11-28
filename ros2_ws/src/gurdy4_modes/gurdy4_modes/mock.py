"""Mock robot + mock world for the mode manager and decision tests (seconds, no ROS / Gazebo).

MockRobot: kinematic point model. On the ground it walks at <= walk speed; armed + controller on, it tracks a velocity
command with a first-order lag; feet touch the floor at z = 0. Battery drains with the budget powers (state.py).
Faults can be injected (tilt, battery, payload, feet contact) to test the guards.
MockWorld: rectangle rooms (Gurdy 3.0 lab4 layout by default), avoided rooms, a geofence, wall-top / ceiling height,
obstacles (circles with a height), people (points), sloped patches.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .state import RobotState, hover_power_w, pct_of_battery, stand_power_w, walk_power_w

LAB4_ROOMS = {"room A": (-2.0, -2.0, 2.0, 2.0), "room B": (2.0, -2.0, 6.0, 2.0),
              "room C": (-2.0, 2.0, 2.0, 6.0), "room D": (2.0, 2.0, 6.0, 6.0)}


@dataclass
class Obstacle:
    x: float
    y: float
    r: float
    h: float
    name: str = ""


@dataclass
class MockWorld:
    rooms: dict = field(default_factory=lambda: dict(LAB4_ROOMS))
    avoid: set = field(default_factory=set)
    ceiling_m: float = 1.0                   # lab4: wall tops (no ceiling); treated as a ceiling
    obstacles: list = field(default_factory=list)
    people: list = field(default_factory=list)          # [(x, y)]
    slopes: list = field(default_factory=list)          # [(x, y, r, slope_deg)]

    def room_of(self, x, y):
        for k, (x0, y0, x1, y1) in self.rooms.items():
            if x0 <= x <= x1 and y0 <= y <= y1:
                return k
        return None

    def in_geofence(self, x, y) -> bool:
        return self.room_of(x, y) is not None

    def allowed(self, x, y) -> bool:
        """Inside the geofence and not in an avoided room (never entered, never flown over)."""
        r = self.room_of(x, y)
        return r is not None and r not in self.avoid

    def ceiling_at(self, x, y) -> float:
        return self.ceiling_m

    def obstacle(self, name):
        return next((o for o in self.obstacles if o.name == name), None)

    def obstacle_top(self, x, y, radius=0.0, exclude=None, margin=0.0) -> float:
        """Highest obstacle within radius. exclude = (x, y, r, h) of the object held in the claw: an obstacle is skipped
        only if it fits INSIDE that volume + margin (footprint and height): the world model keeps a picked object's
        entry where it lay (Gazebo run 20261128_035237: the carried box blocked the takeoff)."""
        out = 0.0
        for o in self.obstacles:
            if math.hypot(o.x - x, o.y - y) >= o.r + radius:
                continue
            if exclude is not None:
                ex, ey, er, eh = exclude
                if math.hypot(o.x - ex, o.y - ey) + o.r <= er + margin and o.h <= eh + margin:
                    continue
            out = max(out, o.h)
        return out

    def nearest_person(self, x, y) -> float:
        return min([math.hypot(px - x, py - y) for px, py in self.people] or [math.inf])

    def ground_clear(self, x, y, radius, max_slope_deg, ignore=None) -> tuple[bool, str]:
        if not self.allowed(x, y):
            return False, "outside the allowed area"
        for o in self.obstacles:
            if ignore is not None and o.name == ignore:
                continue
            if math.hypot(o.x - x, o.y - y) < o.r + radius:
                return False, f"obstacle {o.name or 'object'} within {radius:.2f} m"
        for px, py in self.people:
            if math.hypot(px - x, py - y) < radius + 0.5:
                return False, "a person is there"
        for sx, sy, sr, deg in self.slopes:
            if math.hypot(sx - x, sy - y) < sr + radius and deg > max_slope_deg:
                return False, f"ground slope {deg:.0f} deg"
        x0, y0, x1, y1 = self.rooms[self.room_of(x, y)]
        if min(x - x0, x1 - x, y - y0, y1 - y) < radius:
            return False, "too close to a wall"
        return True, ""

    def nearest_clear(self, x, y, radius, max_slope_deg, search_m, step=0.1):
        """Nearest clear landing point within search_m (rings of `step`), or None."""
        ok, _ = self.ground_clear(x, y, radius, max_slope_deg)
        if ok:
            return (x, y)
        r = step
        while r <= search_m + 1e-9:
            n = max(8, int(2 * math.pi * r / step))
            for k in range(n):
                a = 2 * math.pi * k / n
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                if self.ground_clear(px, py, radius, max_slope_deg)[0]:
                    return (px, py)
            r += step
        return None


class MockRobot:
    def __init__(self, robot_cfg: dict, x=0.0, y=0.0, battery_pct=100.0):
        self.cfg = robot_cfg
        self.s = RobotState(x=x, y=y, battery_pct=battery_pct)
        self.ctrl_enabled = False
        self.cmd = (0.0, 0.0, 0.0)
        self.walk_cmd = (0.0, 0.0)
        self.lag_s = 0.3
        self.leg_move_s = 0.6            # time for a leg pose change (servo slew, est.)
        self.leg_fault = False           # test: legs never reach the commanded pose
        self._leg_t = 0.0
        self.log: list = []

    # ---- interface used by the mode manager (the ROS backend implements the same calls)
    def state(self) -> RobotState:
        return RobotState(**self.s.__dict__)

    def arm(self):
        self.s.armed = True
        self.log.append("arm")

    def disarm(self):
        self.s.armed = False
        self.ctrl_enabled = False
        self.cmd = (0.0, 0.0, 0.0)
        self.log.append("disarm")

    def enable_flight_controller(self, on: bool):
        self.ctrl_enabled = on and self.s.armed
        self.log.append(f"controller {'on' if on else 'off'}")

    def set_velocity(self, vx, vy, vz):
        self.cmd = (vx, vy, vz)

    def walk(self, vx, vy):
        self.walk_cmd = (vx, vy)

    def set_leg_pose(self, name: str):
        if name != self.s.leg_pose or self.s.legs_moving:
            self.s.legs_moving = True
            self._leg_t = self.leg_move_s
        self.s.leg_pose = name
        self.log.append(f"legs {name}")

    # ---- simulation
    def step(self, dt: float):
        s = self.s
        if s.legs_moving and not self.leg_fault:
            self._leg_t -= dt
            if self._leg_t <= 0:
                s.legs_moving = False
        flying = self.ctrl_enabled and s.armed
        if flying:
            a = min(1.0, dt / self.lag_s)
            s.vx += a * (self.cmd[0] - s.vx)
            s.vy += a * (self.cmd[1] - s.vy)
            s.vz += a * (self.cmd[2] - s.vz)
            if s.z <= 0.0 and s.vz < 0:
                s.vz = 0.0
            p = hover_power_w(self.cfg, s.payload_kg)
        else:
            vmax = self.cfg["speeds"]["walk_mps"]
            vx, vy = self.walk_cmd
            n = math.hypot(vx, vy)
            if n > vmax:
                vx, vy = vx * vmax / n, vy * vmax / n
            s.vx, s.vy = vx, vy
            s.vz = -0.5 if s.z > 0 else 0.0      # unpowered: falls (only after a fault; the manager never does this)
            p = walk_power_w(self.cfg) if n > 1e-6 else stand_power_w(self.cfg)
        s.x += s.vx * dt
        s.y += s.vy * dt
        s.z = max(0.0, s.z + s.vz * dt)
        s.feet_contact = 4 if s.z <= 1e-3 else 0
        s.battery_pct = max(0.0, s.battery_pct - pct_of_battery(self.cfg, p * dt))
        s.t += dt
