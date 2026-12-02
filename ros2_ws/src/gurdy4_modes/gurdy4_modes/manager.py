"""Mode manager: walking <-> takeoff -> flying -> landing -> standing, plus emergency land and e-stop (design.md 6).

Pure Python; talks to a robot backend (MockRobot today, a ROS backend later: same calls) and a world view (MockWorld
today, the VLN world + semantic map later). Every refusal returns a Code + a plain-English reason for the agent's reply.

Requests: walk(vx, vy) | stop() | takeoff(altitude) | fly_to(x, y, z) | land(x=None, y=None) | estop() | reset() | abort()
Mode changes go through _set, which refuses anything not in state.TRANSITIONS (logged as "illegal").
Takeoff has two stages: "legs" (legs to the landing pose, motors NOT armed; cancel -> STANDING) and "climb" (armed).
tick(dt): called at a fixed rate; runs the takeoff / landing sequences and the automatic rules:
  airborne, battery < land_pct -> LANDING at the nearest clear spot; < emergency_land_pct -> EMERGENCY_LAND now;
  airborne outside the allowed area (geofence / avoided room) -> EMERGENCY_LAND (honest: should never happen);
  airborne too close to a person -> stop horizontal motion, hold (the planner must route round).
"""
from __future__ import annotations

import math

from .state import AIRBORNE, FLAG_TRANSITIONS, TRANSITIONS, Code, Mode, Result

LEG_MOVE_TIMEOUT_S = 3.0


class ModeManager:
    def __init__(self, robot, world, cfg: dict, flags: dict, robot_cfg: dict):
        self.robot, self.world, self.cfg, self.flags, self.rcfg = robot, world, cfg, flags, robot_cfg
        self.mode = Mode.STANDING
        self.events: list[tuple[float, str, str]] = []     # (t, kind, text)
        self._stable_since: float | None = None
        self._target_alt = 0.0
        self._goal: tuple | None = None                     # fly_to goal (x, y, z)
        self._land_xy: tuple | None = None
        self._land_cause: str | None = None                # request | battery | grip (landing_abort_hover)
        self._pos_hold: tuple | None = None                 # hold_position() target (x, y, z) while FLYING
        self._last_goal: tuple | None = None                # the last fly_to goal reached
        self._phase_t0 = 0.0
        self._t = 0.0
        self.takeoff_stage: str | None = None              # "legs" | "climb" while in TAKEOFF

    # ------------------------------------------------------------------ helpers
    def _ev(self, kind, text):
        self.events.append((self._t, kind, text))

    def _refuse(self, code: Code, reason: str, **data) -> Result:
        self._ev("refused", f"{code.value}: {reason}")
        return Result(False, code, reason, data)

    def _set(self, mode: Mode, why: str = "") -> bool:
        if mode == self.mode:
            return True
        flag = FLAG_TRANSITIONS.get((self.mode, mode))
        if mode not in TRANSITIONS[self.mode] and not (flag and self.flags.get(flag)):
            self._ev("illegal", f"{self.mode.value} -> {mode.value} refused" + (f" ({why})" if why else ""))
            return False
        self._ev("mode", f"{self.mode.value} -> {mode.value}" + (f" ({why})" if why else ""))
        self.mode = mode
        self._phase_t0 = self._t
        if mode != Mode.FLYING:
            self._pos_hold = None
        if mode != Mode.TAKEOFF:
            self.takeoff_stage = None
        return True

    def _moving_fast(self, s) -> str | None:
        sw = self.cfg["switch"]
        if self.mode in AIRBORNE:
            if s.ground_speed > sw["max_air_speed_mps"] or abs(s.vz) > sw["max_air_vz_mps"]:
                return f"moving at {s.ground_speed:.2f} m/s (vz {s.vz:.2f}); slow down first"
        elif s.ground_speed > sw["max_ground_speed_mps"]:
            return f"walking at {s.ground_speed:.2f} m/s; stop first"
        return None

    def max_altitude(self, x, y) -> float:
        f = self.cfg["flight"]
        return min(f["max_altitude_indoor_m"], self.world.ceiling_at(x, y) - f["ceiling_margin_m"])

    def landing_ok(self, x, y, ignore=None) -> tuple[bool, str]:
        L = self.cfg["landing"]
        d = self._person_too_close(x, y)
        if d is not None:
            return False, f"a person is {d:.1f} m from it (minimum {self.cfg['flight']['person_min_distance_m']} m)"
        if ignore is not None:
            return self.world.ground_clear(x, y, L["clear_radius_m"], L["max_slope_deg"], ignore=ignore)
        return self.world.ground_clear(x, y, L["clear_radius_m"], L["max_slope_deg"])

    def stable_stance(self, s) -> tuple[bool, str]:
        st = self.cfg["stance"]
        if s.feet_contact < st["min_feet_contact"]:
            return False, f"only {s.feet_contact} feet on the ground"
        if s.tilt_deg > st["max_tilt_deg"]:
            return False, f"tilted {s.tilt_deg:.1f} deg"
        if s.ground_speed > st["max_speed_mps"] or abs(s.vz) > st["max_speed_mps"]:
            return False, "body not still"
        if s.legs_moving:
            return False, "legs still moving"
        if self._stable_since is None or self._t - self._stable_since < st["settle_s"]:
            return False, "stance not settled yet"
        return True, ""

    def payload_ok_for_flight(self, s) -> Result:
        lim = self.rcfg["payload"]["limit_kg"]
        if s.holding and s.payload_kg <= 0.0:
            return Result(False, Code.PAYLOAD_OVER_LIMIT, "holding an object of unknown mass: not flying with it")
        if s.payload_kg > lim + 1e-9:
            return Result(False, Code.PAYLOAD_OVER_LIMIT, f"carrying {s.payload_kg * 1000:.0f} g; the flight limit is {lim * 1000:.0f} g")
        if s.payload_kg > 0:
            if not self.flags.get("carry_in_flight"):
                return Result(False, Code.CARRY_IN_FLIGHT_OFF, "flying with an object is switched off")
            if self.cfg["payload"]["grip_confirm_required"] and not s.grip_confirmed:
                return Result(False, Code.GRIP_UNCONFIRMED, "the grip on the object is not confirmed")
        return Result(True)

    def _person_too_close(self, x, y) -> float | None:
        d = self.world.nearest_person(x, y)
        return d if d < self.cfg["flight"]["person_min_distance_m"] else None

    # ------------------------------------------------------------------ requests
    def walk(self, vx, vy) -> Result:
        s = self.robot.state()
        if self.mode == Mode.STOPPED:
            return self._refuse(Code.STOPPED, "e-stop is active; say reset first")
        if self.mode not in (Mode.STANDING, Mode.WALKING):
            return self._refuse(Code.WRONG_MODE, f"cannot walk while {self.mode.value}")
        if s.battery_pct < self.cfg["battery"]["critical_pct"]:
            return self._refuse(Code.BATTERY_LOW, f"battery {s.battery_pct:.0f} %: critical")
        if not self.world.allowed(s.x + vx, s.y + vy):
            return self._refuse(Code.NO_FLY_ZONE, "that direction leaves the allowed area")
        self.robot.walk(vx, vy)
        self._set(Mode.WALKING if math.hypot(vx, vy) > 0 else Mode.STANDING, "walk")
        return Result(True)

    def stop(self) -> Result:
        """Always accepted. Ground: stop walking. Air: hover in place (not a landing)."""
        if self.mode in (Mode.STANDING, Mode.WALKING):
            self.robot.walk(0.0, 0.0)
            self._set(Mode.STANDING, "stop")
        elif self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            self._cancel_takeoff("stop before the motors armed")
        elif self.mode in (Mode.FLYING, Mode.TAKEOFF):
            self._goal = None
            self.robot.set_velocity(0.0, 0.0, 0.0)
            if self.mode == Mode.TAKEOFF:
                self._set(Mode.FLYING, "stop during takeoff: hover")
        elif self.mode == Mode.LANDING:
            pass                                              # a landing continues (stopping it would leave it hanging)
        return Result(True)

    def takeoff(self, altitude: float | None = None) -> Result:
        s = self.robot.state()
        f, b = self.cfg["flight"], self.cfg["battery"]
        alt = altitude if altitude is not None else f["takeoff_altitude_m"]
        if not self.flags.get("flight_enabled"):
            return self._refuse(Code.FLIGHT_DISABLED, "flight is switched off")
        if self.mode == Mode.STOPPED:
            return self._refuse(Code.STOPPED, "e-stop is active; say reset first")
        why = self._moving_fast(s)
        if why:
            return self._refuse(Code.MOVING_TOO_FAST, why)
        if self.mode != Mode.STANDING:
            return self._refuse(Code.WRONG_MODE, f"take off only from standing, not while {self.mode.value}")
        if s.battery_pct < b["takeoff_min_pct"]:            # before the stance check: the more useful reason
            return self._refuse(Code.BATTERY_LOW, f"battery {s.battery_pct:.0f} % (take off needs {b['takeoff_min_pct']} %)")
        ok, why = self.stable_stance(s)
        if not ok:
            return self._refuse(Code.NOT_STABLE, why)
        p = self.payload_ok_for_flight(s)
        if not p:
            return self._refuse(p.code, p.reason)
        if not self.world.allowed(s.x, s.y):
            return self._refuse(Code.NO_FLY_ZONE, "not allowed to fly here")
        d = self._person_too_close(s.x, s.y)
        if d is not None:
            return self._refuse(Code.PERSON_NEAR, f"a person is {d:.1f} m away (minimum {f['person_min_distance_m']} m)")
        cap = self.max_altitude(s.x, s.y)
        if alt > cap + 1e-9:
            return self._refuse(Code.ALTITUDE_LIMIT, f"{alt:.2f} m is above the limit here ({cap:.2f} m)")
        held = s.held if (s.held is not None and s.grip_confirmed) else None
        top = self.world.obstacle_top(s.x, s.y, self.cfg["landing"]["clear_radius_m"], exclude=held,
                                      margin=self.cfg["payload"].get("held_exclusion_margin_m", 0.03))
        if top > 0:
            return self._refuse(Code.CEILING_LOW, "something is above or right next to the robot")
        self._target_alt = alt
        # legs to the landing pose FIRST; the motors arm only once the legs report the pose reached (_fly_step)
        self.robot.set_leg_pose("land")
        self._set(Mode.TAKEOFF, f"to {alt:.2f} m: legs to the landing pose")
        self.takeoff_stage = "legs"
        return Result(True)

    def leg_timeout_s(self) -> float:
        L = self.cfg.get("legs", {})
        if self.flags.get("leg_step_sequence"):
            return float(L.get("stepwise_pose_timeout_s", 20.0))
        return float(L.get("pose_timeout_s", LEG_MOVE_TIMEOUT_S))

    def _cancel_takeoff(self, why):
        """Only before arming: the robot is still standing, motors off."""
        self.robot.enable_flight_controller(False)
        self.robot.disarm()
        self._set(Mode.STANDING, why)

    def fly_to(self, x, y, z) -> Result:
        s = self.robot.state()
        if self.mode == Mode.EMERGENCY_LAND:
            return self._refuse(Code.EMERGENCY, "emergency landing in progress")
        if self.mode != Mode.FLYING:
            return self._refuse(Code.WRONG_MODE, f"not flying ({self.mode.value})")
        if not self.world.allowed(x, y):
            return self._refuse(Code.NO_FLY_ZONE, "that point is outside the allowed area or in an avoided room")
        cap = self.max_altitude(x, y)
        if z > cap + 1e-9:
            return self._refuse(Code.ALTITUDE_LIMIT, f"{z:.2f} m is above the limit ({cap:.2f} m)")
        if self._person_too_close(x, y) is not None:
            return self._refuse(Code.PERSON_NEAR, "the goal is too close to a person")
        self._goal = (x, y, z)
        self._pos_hold = None
        return Result(True)

    def hold_position(self, x: float | None = None, y: float | None = None, z: float | None = None) -> Result:
        """Hold the last goal reached (x, y and altitude) with the goal-tracking P loop until the next fly_to / land or
        mode change. Used by Locate (flag belly_camera): with no hold after "fly to" (wind_hold off) the body drifted
        161 mm while Locate waited for a settled hover (Gazebo vision run 20261129_095337, 12.0 -> 13.45 s), so the
        land-over started 141 mm from its target."""
        if self.mode != Mode.FLYING:
            return self._refuse(Code.WRONG_MODE, f"not flying ({self.mode.value})")
        s = self.robot.state()
        g = self._goal or self._last_goal
        hx, hy, hz = (g[0], g[1], g[2]) if g else (s.x, s.y, s.z)
        if x is not None:                                   # an explicit point (Land: the landing point)
            hx, hy = x, y
            hz = hz if z is None else z
        if not self.world.allowed(hx, hy) or self._person_too_close(hx, hy) is not None:
            return self._refuse(Code.NO_FLY_ZONE, "hold point not allowed")
        self._pos_hold = (hx, hy, hz)
        self._goal = None
        self._ev("hold", "holding ({:.3f}, {:.3f}, {:.2f})".format(*self._pos_hold))
        return Result(True)

    def set_leg_pose(self, pose: str) -> Result:
        """Leg pose change: on the ground only (STANDING, still). In the air the legs stay in the landing pose."""
        if pose not in self.rcfg["legs"]["poses"]:
            return self._refuse(Code.WRONG_MODE, f"unknown leg pose {pose}")
        if self.mode != Mode.STANDING:
            return self._refuse(Code.WRONG_MODE, f"leg poses change only while standing, not while {self.mode.value}")
        self.robot.set_leg_pose(pose)
        self._stable_since = None                          # the stance must settle again before a takeoff
        return Result(True)

    def straddle_ok(self, x, y, name) -> tuple[bool, str]:
        """Landing over a small object (flag straddle_grasp): it must sit between the feet, under the open claw."""
        if not self.flags.get("straddle_grasp"):
            return False, "landing over an object is switched off"
        o = self.world.obstacle(name)
        if o is None:
            return False, f"no object called {name}"
        S = self.cfg["straddle"]
        if o.r > S["max_object_radius_m"]:
            return False, f"{name} is too wide to land over ({o.r * 2 * 100:.0f} cm)"
        if o.h > S["max_object_height_m"]:
            return False, f"{name} is too tall to land over ({o.h * 100:.1f} cm, max {S['max_object_height_m'] * 100:.1f} cm)"
        if math.hypot(o.x - x, o.y - y) > S["center_tol_m"]:
            return False, f"the landing point is not centred on {name}"
        return True, ""

    def land(self, x=None, y=None, straddle: str | None = None) -> Result:
        s = self.robot.state()
        if self.mode == Mode.EMERGENCY_LAND:
            return self._refuse(Code.EMERGENCY, "emergency landing in progress")
        if self.mode not in (Mode.FLYING, Mode.TAKEOFF):
            return self._refuse(Code.WRONG_MODE, f"not flying ({self.mode.value})")
        if self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            self._cancel_takeoff("land before the motors armed: takeoff cancelled")
            return Result(True)
        why = self._moving_fast(s)
        if why:
            return self._refuse(Code.MOVING_TOO_FAST, why)
        x = s.x if x is None else x
        y = s.y if y is None else y
        if straddle:
            ok, why = self.straddle_ok(x, y, straddle)
            if not ok:
                return self._refuse(Code.LANDING_NOT_CLEAR, why)
        ok, why = self.landing_ok(x, y, ignore=straddle)
        if not ok:
            return self._refuse(Code.LANDING_NOT_CLEAR, f"landing spot not clear: {why}")
        self._land_xy = (x, y)
        self._goal = None
        self._land_cause = "request"
        self._set(Mode.LANDING, f"at ({x:.2f}, {y:.2f})")
        return Result(True)

    def abort_landing(self) -> Result:
        """Flag landing_abort_hover (user decision 2026-12-02): stop a NORMAL commanded descent and hover at the current
        height. Never a battery / grip-loss landing or an emergency landing; never below landing.abort_hover_min_alt_m
        (then the landing finishes)."""
        s = self.robot.state()
        if not self.flags.get("landing_abort_hover"):
            return self._refuse(Code.WRONG_MODE, "landing abort to hover is switched off (flag landing_abort_hover)")
        if self.mode != Mode.LANDING:
            return self._refuse(Code.WRONG_MODE, f"not in a normal landing ({self.mode.value})")
        if self._land_cause != "request":
            return self._refuse(Code.WRONG_MODE, f"a {self._land_cause} landing is never aborted"
                                + (" (battery rule)" if self._land_cause == "battery" else ""))
        zmin = self.cfg["landing"]["abort_hover_min_alt_m"]
        if s.z < zmin:
            return self._refuse(Code.WRONG_MODE, f"{s.z:.2f} m is below the {zmin:.2f} m minimum: finishing the landing")
        if not self._set(Mode.FLYING, f"landing aborted at {s.z:.2f} m: hover"):
            return self._refuse(Code.WRONG_MODE, "transition refused")
        self._pos_hold = (s.x, s.y, s.z)
        self._goal = None
        self._land_cause = None
        return Result(True)

    def estop(self) -> Result:
        """Ground: stop everything, disarm. Air: NEVER cut the motors - emergency land."""
        if self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            self._cancel_takeoff("e-stop before the motors armed")      # TAKEOFF -> STANDING -> STOPPED below
        if self.mode in AIRBORNE:
            self._start_emergency("e-stop while airborne")
        else:
            self.robot.walk(0.0, 0.0)
            self.robot.disarm()
            self._set(Mode.STOPPED, "e-stop")
        return Result(True)

    def abort(self) -> Result:
        """Mission abort. Air: emergency descent (never a motor cut). Takeoff before arming: cancel. Ground: stop
        walking and stand (unlike estop, no STOPPED latch)."""
        if self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            self._cancel_takeoff("abort before the motors armed")
        elif self.mode in AIRBORNE:
            if self.mode != Mode.EMERGENCY_LAND:
                self._start_emergency("abort")
        elif self.mode == Mode.WALKING:
            self.robot.walk(0.0, 0.0)
            self._set(Mode.STANDING, "abort")
        return Result(True)

    def reset(self) -> Result:
        if self.mode != Mode.STOPPED:
            return Result(True)
        self._set(Mode.STANDING, "reset")
        return Result(True)

    # ------------------------------------------------------------------ automatic behaviour
    def _start_emergency(self, why: str):
        if self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            self._cancel_takeoff(f"{why} before the motors armed")          # still on the ground: just cancel
            return
        s = self.robot.state()
        L = self.cfg["landing"]
        spot = self.world.nearest_clear(s.x, s.y, L["clear_radius_m"], L["max_slope_deg"], L["search_radius_m"])
        self._land_xy = spot if spot else (s.x, s.y)
        self._goal = None
        if spot is None:
            self._ev("warning", "no clear spot within reach: landing straight down, slowly")
        self._set(Mode.EMERGENCY_LAND, why)

    def tick(self, dt: float):
        self._t += dt
        s = self.robot.state()
        st, b, f = self.cfg["stance"], self.cfg["battery"], self.cfg["flight"]

        still = (s.feet_contact >= st["min_feet_contact"] and s.tilt_deg <= st["max_tilt_deg"]
                 and s.ground_speed <= st["max_speed_mps"] and abs(s.vz) <= st["max_speed_mps"]
                 and not s.legs_moving)
        if still and self.mode in (Mode.STANDING, Mode.STOPPED):
            if self._stable_since is None:
                self._stable_since = self._t
        else:
            self._stable_since = None

        if self.mode in AIRBORNE:
            if self.mode != Mode.EMERGENCY_LAND:
                if s.battery_pct < b["emergency_land_pct"]:
                    self._start_emergency(f"battery {s.battery_pct:.0f} %")
                elif not self.world.allowed(s.x, s.y):
                    self._start_emergency("left the allowed area")
                elif (s.payload_kg > 0 and not s.grip_confirmed and self.mode == Mode.FLYING
                      and self.cfg["payload"]["grip_confirm_required"]):
                    L = self.cfg["landing"]
                    spot = self.world.nearest_clear(s.x, s.y, L["clear_radius_m"], L["max_slope_deg"], L["search_radius_m"])
                    if spot:
                        self._land_xy, self._goal, self._land_cause = spot, None, "grip-loss"
                        self._set(Mode.LANDING, "grip lost in flight: landing")
                    else:
                        self._start_emergency("grip lost in flight, no clear spot near")
                elif s.battery_pct < b["land_pct"] and self.mode in (Mode.FLYING, Mode.TAKEOFF):
                    L = self.cfg["landing"]
                    spot = self.world.nearest_clear(s.x, s.y, L["clear_radius_m"], L["max_slope_deg"], L["search_radius_m"])
                    if spot:
                        self._land_xy, self._goal, self._land_cause = spot, None, "battery"
                        self._set(Mode.LANDING, f"battery {s.battery_pct:.0f} %: landing")
                    else:
                        self._start_emergency(f"battery {s.battery_pct:.0f} %, no clear spot near")
            self._fly_step(s, f)
        elif self.mode == Mode.WALKING and s.battery_pct < b["critical_pct"]:
            self.robot.walk(0.0, 0.0)
            self._set(Mode.STANDING, f"battery {s.battery_pct:.0f} %: critical, stopped")

    def _hold_v(self, s):
        """Flag wind_hold: P position hold (gain 1.0, the goal-tracking gain; capped at the cruise speed) on the takeoff
        point / the last goal. Off: zero velocity, as before (a wind offset after arrival was never corrected)."""
        hold = getattr(self, "_hold_xy", None)
        if not self.flags.get("wind_hold") or hold is None:
            return 0.0, 0.0
        dx, dy = hold[0] - s.x, hold[1] - s.y
        d = math.hypot(dx, dy)
        v = min(self.rcfg["speeds"]["fly_mps"], 1.0 * d)
        return (v * dx / d, v * dy / d) if d > 1e-6 else (0.0, 0.0)

    def _fly_step(self, s, f):
        climb = self.rcfg["speeds"]["climb_mps"]
        if self.mode == Mode.TAKEOFF and self.takeoff_stage == "legs":
            if s.leg_pose == "land" and not s.legs_moving:
                st = self.cfg["stance"]
                if s.feet_contact < st["min_feet_contact"] or s.tilt_deg > st["max_tilt_deg"]:
                    self._cancel_takeoff(f"stance lost while moving the legs ({s.feet_contact} feet, tilt {s.tilt_deg:.1f} deg)")
                    return
                self.robot.arm()
                self._hold_xy = (s.x, s.y)            # flag wind_hold: the climb holds the takeoff point
                self.robot.enable_flight_controller(True)
                self.takeoff_stage = "climb"
                self._phase_t0 = self._t
                self._ev("takeoff", "legs in the landing pose: armed")
            elif self._t - self._phase_t0 > self.leg_timeout_s():
                self._cancel_takeoff(f"legs did not reach the landing pose in {self.leg_timeout_s():.0f} s")
            return
        if self.mode == Mode.TAKEOFF:
            err = self._target_alt - s.z
            hx, hy = self._hold_v(s)
            self.robot.set_velocity(hx, hy, max(-climb, min(climb, 2.0 * err)))
            if abs(err) < 0.05 and abs(s.vz) < 0.1:
                self._set(Mode.FLYING, f"at {s.z:.2f} m")
            elif self._t - self._phase_t0 > f["takeoff_timeout_s"]:
                self._start_emergency("takeoff timeout")
        elif self.mode == Mode.FLYING:
            if self._goal:
                gx, gy, gz = self._goal
                dx, dy, dz = gx - s.x, gy - s.y, gz - s.z
                d = math.hypot(dx, dy)
                v = min(self.rcfg["speeds"]["fly_mps"], 1.0 * d)
                vx, vy = (v * dx / d, v * dy / d) if d > 1e-6 else (0.0, 0.0)
                nx, ny = s.x + vx * 0.5, s.y + vy * 0.5
                if self._person_too_close(nx, ny) is not None:
                    self._ev("hold", "person ahead: holding position")
                    self._goal = None
                    self.robot.set_velocity(0.0, 0.0, 0.0)
                    return
                self.robot.set_velocity(vx, vy, max(-climb, min(climb, 2.0 * dz)))
                if d < 0.05 and abs(dz) < 0.05:
                    self._goal = None
                    self._last_goal = (gx, gy, gz)
                    self._hold_xy = (gx, gy)           # flag wind_hold: keep holding the goal after arrival
                    self._ev("arrived", f"({gx:.2f}, {gy:.2f}, {gz:.2f})")
            elif self._pos_hold is not None:
                gx, gy, gz = self._pos_hold
                dx, dy, dz = gx - s.x, gy - s.y, gz - s.z
                d = math.hypot(dx, dy)
                v = min(self.rcfg["speeds"]["fly_mps"], 1.0 * d)
                vx, vy = (v * dx / d, v * dy / d) if d > 1e-6 else (0.0, 0.0)
                self.robot.set_velocity(vx, vy, max(-climb, min(climb, 2.0 * dz)))
            else:
                hx, hy = self._hold_v(s)
                self.robot.set_velocity(hx, hy, 0.0)
        elif self.mode in (Mode.LANDING, Mode.EMERGENCY_LAND):
            lx, ly = self._land_xy
            dx, dy = lx - s.x, ly - s.y
            d = math.hypot(dx, dy)
            v = min(0.4, 1.0 * d)
            vx, vy = (v * dx / d, v * dy / d) if d > 1e-6 else (0.0, 0.0)
            if self.mode == Mode.EMERGENCY_LAND:
                # fast to 0.3 m, then 0.2 m/s so the touchdown stays <= 0.3 m/s. Was a constant 0.3 m/s to the floor:
                # 0.32 m/s at touchdown on the numpy model (motor lag), found by the mission_test abort episode
                ed = self.cfg["landing"]["emergency_descent_mps"]
                vz = (-ed if s.z > 0.3 else -min(ed, 0.2)) if d < 0.1 else 0.0
            else:
                vz = (-0.3 if s.z > 0.15 else -0.12) if d < 0.1 else 0.0
            self.robot.set_velocity(vx, vy, vz)
            if s.feet_contact >= self.cfg["stance"]["min_feet_contact"] and abs(s.vz) < f["touchdown_vz_mps"] + 0.1 and s.z <= 1e-3:
                self.robot.enable_flight_controller(False)
                self.robot.disarm()
                self.robot.set_leg_pose("stand")
                self._set(Mode.STANDING, "landed")
            elif self.mode == Mode.LANDING and self._t - self._phase_t0 > f["landing_timeout_s"]:
                self._start_emergency("landing timeout")

    # ------------------------------------------------------------------ test / mock helper
    def run(self, seconds: float, dt: float = 0.05, until=None):
        """Step the backend (mock only) and tick; stop early when until(manager) is true."""
        for _ in range(int(round(seconds / dt))):
            self.robot.step(dt)
            self.tick(dt)
            if until and until(self):
                return True
        return False
