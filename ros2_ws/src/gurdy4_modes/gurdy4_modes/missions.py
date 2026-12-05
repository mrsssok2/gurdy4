"""Missions on top of the mode manager (pure Python, tick-driven: the same code runs on the mock, the numpy flight
model and, later, the ROS backend).

* RouteMission (flag `mode_switch_mission`): a route of legs; at the START of each leg the energy-aware decision
  (decision.decide, with the battery at that moment) picks walk or fly. A flown leg = stop -> stable stance -> takeoff
  (legs to the landing pose first, manager) -> fly_to -> land at the goal -> stand; then the next leg may walk again.
* ClawMission (flags `claw_controller`, `carry_in_flight`, `straddle_grasp`): fly to the object -> straddle-land over
  it -> crouch -> close -> "object secured" -> legs to the landing pose -> take off -> fly back -> land -> release.

Every step goes through ModeManager requests, so all its guards apply; a refusal or an emergency ends the mission
with the reason. Abort = manager.abort() (emergency descent in the air, never a motor cut).
"""
from __future__ import annotations

import math

import numpy as np
from dataclasses import dataclass, field

from .decision import LegInfo, decide
from .state import Mode, Result


class StepFailed(Exception):
    pass


@dataclass
class Ctx:
    mm: object                      # ModeManager
    claw: object | None = None      # gurdy4_walk.claw.Claw (ClawMission)
    t: float = 0.0
    located: tuple | None = None    # object xy from the belly camera (Locate step, flag belly_camera)


# ------------------------------------------------------------------ steps
class Step:
    timeout_s = 30.0
    name = "step"

    def start(self, c: Ctx) -> Result:
        return Result(True)

    def done(self, c: Ctx) -> bool:
        return True

    def __repr__(self):
        return self.name


def _air_fail(c: Ctx):
    if c.mm.mode == Mode.EMERGENCY_LAND:
        raise StepFailed("emergency landing: " + next((e[2] for e in reversed(c.mm.events) if e[1] == "mode"), ""))


@dataclass
class WalkTo(Step):
    x: float
    y: float
    tol: float = 0.05
    timeout_s: float = 600.0

    @property
    def name(self):
        return f"walk to ({self.x:.2f}, {self.y:.2f})"

    def start(self, c):
        return Result(True)

    def done(self, c):
        s = c.mm.robot.state()
        dx, dy = self.x - s.x, self.y - s.y
        d = math.hypot(dx, dy)
        if d < self.tol:
            c.mm.stop()
            return True
        if getattr(c.mm.robot, "teleport_walk", False):
            # Gazebo before the gait exists (S4): the manager goes WALKING (all its walk checks apply), the body is
            # teleported to the goal (CLAUDE.md: teleport when walking is not what is tested)
            r = c.mm.walk(0.05 * dx / d, 0.05 * dy / d)
            if not r:
                raise StepFailed(f"walk refused: {r.reason}")
            if not getattr(self, "_teleported", False):
                c.mm.robot.teleport_to(self.x, self.y)
                self._teleported = True
            return False
        v = min(c.mm.rcfg["speeds"]["walk_mps"], 1.0 * d)
        r = c.mm.walk(v * dx / d, v * dy / d)
        if not r:
            raise StepFailed(f"walk refused: {r.reason}")
        return False


@dataclass
class WaitStable(Step):
    """Standing still with a settled stance (the manager's takeoff precondition)."""
    timeout_s: float = 5.0
    name: str = "wait for a stable stance"

    def start(self, c):
        c.mm.stop()
        if c.mm.flags.get("leg_step_sequence"):              # INC-2026-12-05-01: the legs may still be re-placing one at
            self.timeout_s = max(self.timeout_s, c.mm.leg_timeout_s() + 1.0)   # a time after a touchdown (as Legs does)
        return Result(True)

    def done(self, c):
        return c.mm.mode == Mode.STANDING and c.mm.stable_stance(c.mm.robot.state())[0]


@dataclass
class Takeoff(Step):
    alt: float
    timeout_s: float = 25.0

    @property
    def name(self):
        return f"take off to {self.alt:.2f} m"

    def start(self, c):
        return c.mm.takeoff(self.alt)

    def done(self, c):
        _air_fail(c)
        if c.mm.mode == Mode.STANDING:
            raise StepFailed("takeoff cancelled: " + c.mm.events[-1][2])
        return c.mm.mode == Mode.FLYING


@dataclass
class FlyTo(Step):
    x: float
    y: float
    z: float
    tol: float = 0.08
    timeout_s: float = 60.0

    @property
    def name(self):
        return f"fly to ({self.x:.2f}, {self.y:.2f}, {self.z:.2f})"

    def start(self, c):
        return c.mm.fly_to(self.x, self.y, self.z)

    def done(self, c):
        _air_fail(c)
        if c.mm.mode != Mode.FLYING:
            raise StepFailed(f"not flying any more ({c.mm.mode.value})")
        s = c.mm.robot.state()
        if c.mm._goal is None and math.hypot(self.x - s.x, self.y - s.y) > self.tol:
            last = next((e for e in reversed(c.mm.events) if e[1] in ("hold", "arrived")), None)
            if last is not None and last[1] == "hold":
                raise StepFailed("goal dropped: person ahead, holding position")
            # the manager cleared the goal on arrival, then the body overshot past tol (Gazebo, first run): re-issue
            r = c.mm.fly_to(self.x, self.y, self.z)
            if not r:
                raise StepFailed(f"fly_to refused: {r.reason}")
        return (math.hypot(self.x - s.x, self.y - s.y) < self.tol and abs(self.z - s.z) < self.tol
                and s.ground_speed < 0.1 and abs(s.vz) < 0.1)


@dataclass
class Land(Step):
    x: float | None = None
    y: float | None = None
    straddle: str | None = None     # land over this object (flag straddle_grasp)
    timeout_s: float = 40.0

    @property
    def name(self):
        return "land" + (f" over {self.straddle}" if self.straddle else "")

    def start(self, c):
        x, y = self.x, self.y
        if self.straddle and c.located is not None:   # flag belly_camera: land on where the camera saw the object
            x, y = c.located
        self._xy, self._landing = (x, y), False
        S = c.mm.cfg["landing"].get("settle")
        self._w = None
        wit = getattr(c.mm, "landing_witness", None)
        if (wit is not None and c.mm.flags.get("vlm_landing_check") and not self.straddle and S
                and c.mm.mode == Mode.FLYING and x is not None):
            # flag vlm_landing_check: after the settled hover, a camera model may REFUSE this spot (never force one).
            # The map check runs first: a spot the map refuses is refused before the model is asked.
            ok, why = c.mm.landing_ok(x, y)
            if not ok:
                return Result(False, reason=f"landing spot not clear: {why}")
            W = c.mm.cfg["landing"]["vlm_witness"]
            self._w = {"phase": "settle", "alts": 0, "verdicts": [], "t_req": None, "W": W}
            self.timeout_s += (1 + W["max_alternatives"]) * (W["verdict_timeout_s"] * W["tries"] + W["frame_wait_s"] + 30.0)
        if S and c.mm.mode == Mode.FLYING and x is not None:
            # hover over the landing point until settled, THEN descend (INC-2026-11-29-06): the land-over used to start
            # 50-80 mm out with the velocity integrator wound up from "fly to"
            r = c.mm.hold_position(x, y)
            if r:
                self._settle, self._t0 = S, c.mm._t
                return Result(True)
        return self._land(c)

    def _land(self, c):
        x, y = self._xy
        self._landing = True
        return c.mm.land(x, y, straddle=self.straddle) if self.straddle else c.mm.land(x, y)

    def _settled(self, c):
        S, s = self._settle, c.mm.robot.state()
        fs = getattr(c.mm.robot, "flight_settled", None)
        return (math.hypot(s.x - self._xy[0], s.y - self._xy[1]) <= S["dist_m"] and s.ground_speed <= S["speed_mps"]
                and abs(s.vz) <= S["speed_mps"] and (fs is None or fs(S["drive_mps2"])))

    def done(self, c):
        _air_fail(c)
        if not self._landing:
            if self._w is not None and self._w["phase"] != "settle":
                return self._witness_tick(c)
            if self._settled(c):
                c.mm._ev("land", f"settled over ({self._xy[0]:.3f}, {self._xy[1]:.3f}) after {c.mm._t - self._t0:.2f} s")
            elif c.mm._t - self._t0 > self._settle["timeout_s"]:
                c.mm._ev("land", f"not settled after {self._settle['timeout_s']:.0f} s: landing anyway")
            else:
                return False
            if self._w is not None:
                self._w["phase"], self._w["t_req"] = "frame", c.mm._t
                return False
            r = self._land(c)
            if not r:
                raise StepFailed(f"land refused: {r.reason}")
            return False
        return c.mm.mode == Mode.STANDING


    # ---- flag vlm_landing_check
    def _witness_tick(self, c):
        w, W, mm = self._w, self._w["W"], c.mm
        wit = mm.landing_witness
        if w["phase"] == "fly_alt":
            s = mm.robot.state()
            if (math.hypot(s.x - self._xy[0], s.y - self._xy[1]) <= 0.05 and s.ground_speed < 0.1 and abs(s.vz) < 0.1
                    and mm._goal is None):
                mm.hold_position(*self._xy)
                w["phase"], self._t0 = "settle", mm._t
            return False
        if w["phase"] == "frame":
            z = mm.robot.state().z
            if z < W["check_alt_m"] - 0.05 and not w.get("climbed"):
                w["climbed"] = True                # the disc must fit in the image: climb over the spot, settle, check
                if mm.fly_to(self._xy[0], self._xy[1], W["check_alt_m"]):
                    mm._ev("land", f"climbing to {W['check_alt_m']:.2f} m for the camera check")
                    w["phase"] = "fly_alt"
                    return False
            fr = mm.robot.landing_frame() if hasattr(mm.robot, "landing_frame") else None
            if fr is None or fr["now"] - fr["t"] > W["frame_max_age_s"]:
                if mm._t - w["t_req"] < W["frame_wait_s"]:
                    return False
                from .landing_witness import Verdict
                return self._verdict(c, Verdict("unavailable", reason="no current camera frame"))
            wit.start(fr, self._xy, _ground_z(mm.world, *self._xy))
            w["phase"] = "wait"
        v = wit.poll()
        return False if v is None else self._verdict(c, v)

    def _verdict(self, c, v):
        w, W, mm = self._w, self._w["W"], c.mm
        w["verdicts"].append({"spot": self._xy, **v.as_dict()})
        x, y = self._xy
        if v.status != "veto":
            mm._ev("land", f"camera check at ({x:.2f}, {y:.2f}): {v.status}" + (f" ({v.reason})" if v.reason else ""))
            r = self._land(c)
            if not r:
                raise StepFailed(f"land refused: {r.reason}")
            return False
        from .mock import Obstacle            # the vetoed disc blocks every later landing here (alternatives, emergency)
        mm.world.obstacles.append(Obstacle(x, y, W["crop_radius_m"], 0.0, f"camera check: {v.what or 'something'}"))
        mm._ev("land", f"camera check REFUSED ({x:.2f}, {y:.2f}): it saw {v.what or 'something'!r}")
        if w["alts"] >= W["max_alternatives"]:
            raise StepFailed(f"no landing: the camera check refused this spot and {w['alts']} alternative(s)")
        s = mm.robot.state()
        for alt in _alternatives(mm, w.get("origin", (x, y)), W, (s.x, s.y)):
            if mm.fly_to(alt[0], alt[1], s.z):
                w.setdefault("origin", (x, y))
                w["alts"] += 1
                self._xy, w["phase"] = alt, "fly_alt"
                mm._ev("land", f"trying the alternative ({alt[0]:.2f}, {alt[1]:.2f})")
                return False
        raise StepFailed("no landing: the camera check refused this spot and the map has no clear alternative near it")


def _ground_z(world, x, y):
    """Height of the surface under (x, y) in the manager's world (a platform top), else the floor."""
    return max([o.h for o in getattr(world, "obstacles", []) if o.h > 0.0 and math.hypot(o.x - x, o.y - y) < o.r] or [0.0])


def _alternatives(mm, origin, W, here):
    """Map-clear spots on the alt ring around the first refused spot (vetoed discs are obstacles by now), nearest ring
    first, then nearest to the robot."""
    ox, oy = origin
    a0, a1 = W["alt_ring_m"]
    out = []
    for r in np.arange(a0, a1 + 1e-9, 0.1):
        for k in range(16):
            p = (ox + r * math.cos(2 * math.pi * k / 16), oy + r * math.sin(2 * math.pi * k / 16))
            if mm.landing_ok(*p)[0]:
                out.append((round(float(r), 2), math.hypot(p[0] - here[0], p[1] - here[1]), p))
    return [p for _, _, p in sorted(out)]


@dataclass
class Legs(Step):
    pose: str
    timeout_s: float = 4.0

    @property
    def name(self):
        return f"legs {self.pose}"

    def start(self, c):
        if c.mm.flags.get("leg_step_sequence"):
            self.timeout_s = c.mm.leg_timeout_s() + 1.0          # one leg at a time takes longer
        return c.mm.set_leg_pose(self.pose)

    def done(self, c):
        seq = getattr(c.mm.robot, "seq", None)
        if seq is not None and seq.fault:
            raise StepFailed(f"leg sequence fault: {seq.fault}")
        s = c.mm.robot.state()
        return s.leg_pose == self.pose and not s.legs_moving


@dataclass
class ClawCmd(Step):
    cmd: str                        # "open" | "close" | "release"
    timeout_s: float = 6.0

    @property
    def name(self):
        return f"claw {self.cmd}"

    def start(self, c):
        s = c.mm.robot.state()
        if self.cmd == "open":
            return c.claw.open(s)
        if self.cmd == "close":
            return c.claw.close()
        return c.claw.release(s)

    def done(self, c):
        st = c.claw.state
        if self.cmd == "close":
            if st == "empty":
                raise StepFailed("claw closed on nothing (object missed)")
            return c.claw.secured
        return st == "open"


@dataclass
class Locate(Step):
    """Flag belly_camera: hover over the expected object position until the belly camera's reliable estimates agree
    (modes.yaml vision.locate: n estimates within spread_m), then put that position into the world model (the
    straddle check and the landing use it). Fails if the object is not seen in timeout_s.

    Only frames CAPTURED in a settled hover count (ground speed and |vz| <= settle_speed_mps, roll / pitch <=
    settle_tilt_deg): Gazebo vision runs 2026-11-29 located while the body still moved 0.1-0.3 m/s after "fly to", and
    the frame / pose timing then put the landing 12-32 mm off (INC-2026-11-29-04). A frame captured before the latest
    unsettled moment is never sampled (watermark = the tracker's newest capture time, the camera's own clock); the
    samples already taken are kept, so odometry noise in a hover does not restart the count (Gazebo takeoff hover: 53 %
    of samples settled, longest stretch 0.95 s). The real fix is the capture-time pose (gurdy4_flight/pose_buffer.py)."""
    obj_name: str = "box"
    timeout_s: float = 12.0
    name: str = "locate the object with the belly camera"

    def start(self, c):
        self.samples, self._last_t, self._min_t = [], None, None
        # hold the "fly to" goal while waiting for a settled hover: without it the body drifted 161 mm during Locate
        # (Gazebo vision run 20261129_095337) and the land-over started 141 mm from its target
        return c.mm.hold_position()

    def _settled(self, c, L):
        s = c.mm.robot.state()
        v = L.get("settle_speed_mps", 0.05)
        tilt = math.radians(L.get("settle_tilt_deg", 3.0))
        return s.ground_speed <= v and abs(s.vz) <= v and abs(s.roll) <= tilt and abs(s.pitch) <= tilt

    def done(self, c):
        _air_fail(c)
        tr = getattr(c.mm.robot, "vision", None)
        if tr is None:
            raise StepFailed("no belly camera (flag belly_camera)")
        L = c.mm.cfg["vision"]["locate"]
        if not self._settled(c, L):                   # skip every frame captured up to now; the samples so far
            self._min_t = tr.last_t if tr.last_t is not None else -math.inf   # stay (n must still agree)
            return False
        if self._min_t is None:
            self._min_t = tr.last_t if tr.last_t is not None else -math.inf
        e = tr.last_reliable
        if e is not None and e.t != self._last_t and e.t > self._min_t:
            self._last_t = e.t
            self.samples.append(e.xy_world)
        if len(self.samples) < L["n"]:
            return False
        P = np.asarray(self.samples[-L["n"]:])
        m = P.mean(0)
        if float(np.max(np.hypot(*(P - m).T))) > L["spread_m"]:
            return False
        c.located = (float(m[0]), float(m[1]))
        tr.located = c.located
        o = c.mm.world.obstacle(self.obj_name)
        if o is not None:
            o.x, o.y = c.located
        return True


def claw_offset(c):
    """The object's offset from the claw TCP in the body frame (x along the pads, y the closing direction)."""
    from gurdy4_walk.recentre import offset_body
    r = c.mm.robot
    oxy = r.object_xy() if hasattr(r, "object_xy") else None
    if oxy is None:
        raise StepFailed("object position unknown (not seen)")
    s = r.state()
    yaw = r.yaw() if hasattr(r, "yaw") else 0.0
    return offset_body((s.x, s.y), yaw, oxy, getattr(r, "tcp_body_xy", (0.0, 0.0)))


class PreCloseCheck(Step):
    """Last check before the claw closes (INC-2026-11-30-03): the object's centre must lie within the pads' width along
    the pads (body x; robot.yaml claw.pad.width). Otherwise the whole grip patch sits on one side of the object's centre
    of mass, gravity pitches it about the pad line (held-out v5 try 1: 12.9 mm off, box tipped 13 deg and fell out in
    the climb). Refuses with the reason; never closes on it."""
    name: str = "pre-close check: object within the pad width"

    def start(self, c):
        from gurdy4_walk.recentre import FINGER_HALF_W
        r = c.mm.robot
        rc = getattr(r, "rcfg", None) or getattr(r, "cfg", None) or {}
        half = rc.get("claw", {}).get("pad", {}).get("width", 2 * FINGER_HALF_W) / 2 if isinstance(rc, dict) \
            else FINGER_HALF_W
        e = claw_offset(c)
        if abs(e[0]) > half:
            raise StepFailed(f"object centre {e[0] * 1000:+.1f} mm off the claw along the pads (the pads are "
                             f"{2 * half * 1000:.0f} mm wide): refusing to close, the grip would sit on one side of it")
        return Result(True)

    def done(self, c):
        return True


@dataclass
class Recentre(Step):
    """Flag claw_recentre: after the crouch, move the body (all feet planted, IK) until the claw is over the object.
    Closed loop: measure the object offset (robot.object_xy(): Gazebo box pose = the 'object seen' stand-in; the down
    camera on the robot), shift, re-measure; at most `iters` shifts. Held-out run 20261128_051223: the crouch drifted
    the body 27 mm, the box ended 34.5 mm from the claw and was never secured."""
    # INC-2026-11-30-03: the step used to return "done" after max_iters shifts WHATEVER the residual (held-out v5 try 1
    # closed 12.9 mm off along the pads and lost the box). It now ends only within TOL_M (and YAW_TOL with the palm
    # stop) or fails with the reason. Each Gazebo shift removes only about half the offset (planted feet creep back: 4 of
    # 7 passing palm-stop runs ended 4-6 mm off on the old 3-shift budget), so the position budget is 6 shifts, and
    # squaring up (a yaw step clamped at MAX_YAW_STEP) has its own budget instead of eating the position shifts.
    max_iters: int = 6              # position shifts
    max_yaw_iters: int = 4          # palm stop: squaring-up shifts (|yaw error| > MAX_YAW_STEP), 4 x 4 deg
    timeout_s: float = 8.0
    name: str = "re-centre over the object"

    def _err(self, c):
        return claw_offset(c)

    def start(self, c):
        self.n = 0
        self.n_yaw = 0
        self.history = []
        self.yaw_history = []
        self.shifts = []         # INC-2026-12-03-01: every shift (command, estimate used, error) for the summary
        # palm stop (INC-2026-11-29-12): the re-centre also holds the body square to the box (its yaw mod 90 deg if the
        # robot knows it, else the yaw at the start). In the first palm-stop run the body turned +8.6 deg about the box
        # under the palm while the legs shifted it; the claw then closed on a box 10.9 deg off square.
        self.hold_yaw = bool(c.mm.flags.get("claw_palm_stop"))
        if self.hold_yaw:
            r = c.mm.robot
            y0 = r.yaw() if hasattr(r, "yaw") else 0.0
            oy = r.object_yaw() if hasattr(r, "object_yaw") else None
            from gurdy4_walk.recentre import wrap_mod90
            self.yaw_target = y0 if oy is None else y0 + wrap_mod90(oy - y0)
        return Result(True)

    def _dyaw(self, c):
        if not self.hold_yaw:
            return 0.0
        from gurdy4_walk.recentre import wrap_mod90
        r = c.mm.robot
        return wrap_mod90(self.yaw_target - (r.yaw() if hasattr(r, "yaw") else 0.0))

    def done(self, c):
        from gurdy4_walk.recentre import MAX_YAW_STEP, TOL_M, YAW_TOL
        r = c.mm.robot
        if r.state().legs_moving:
            return False
        e = self._err(c)
        dy = self._dyaw(c)
        self.history.append(float(np.hypot(*e)))
        self.yaw_history.append(dy)
        if np.hypot(*e) <= TOL_M and abs(dy) <= YAW_TOL:
            return True
        squaring = self.hold_yaw and abs(dy) > MAX_YAW_STEP
        kind = "position"
        if squaring and self.n_yaw < self.max_yaw_iters:
            self.n_yaw += 1
            kind = "squaring"
        elif self.n < self.max_iters:
            self.n += 1
        else:                                          # never close on a residual: say what is left (INC-2026-11-30-03)
            raise StepFailed(
                f"cannot re-centre: the claw is still {np.hypot(*e) * 1000:.1f} mm from the object (tolerance "
                f"{TOL_M * 1000:.0f} mm)" + (f", body {np.degrees(dy):+.1f} deg off square (tolerance "
                                             f"{np.degrees(YAW_TOL):.0f} deg)" if self.hold_yaw else "")
                + f" after {self.n} position + {self.n_yaw} squaring shifts: not closing the claw")
        from gurdy4_walk.recentre import MAX_SHIFT_M
        n = float(np.hypot(*e))
        if n > 0.95 * MAX_SHIFT_M:                     # clamp each step; the loop closes the rest (joint limits checked)
            e = e * (0.95 * MAX_SHIFT_M / n)
        if self.hold_yaw:
            dy = max(-MAX_YAW_STEP, min(MAX_YAW_STEP, dy))
            res = r.shift_body(float(e[0]), float(e[1]), dyaw=float(dy))
        else:
            res = r.shift_body(float(e[0]), float(e[1]))
        oxy = r.object_xy() if hasattr(r, "object_xy") else None
        rec = {"k": len(self.shifts) + 1, "kind": kind, "err_mm": round(self.history[-1] * 1000, 1),
               "dx": float(e[0]), "dy": float(e[1]), "dyaw": float(dy) if self.hold_yaw else 0.0,
               "obj_x": None if oxy is None else float(oxy[0]), "obj_y": None if oxy is None else float(oxy[1]),
               "ok": bool(res)}
        self.shifts.append(rec)
        ev = getattr(c.mm, "_ev", None)
        if ev is not None:
            ev("recentre", f"shift {rec['k']} ({rec['kind']}): err {rec['err_mm']:.1f} mm, cmd ({rec['dx'] * 1000:+.1f}, "
               f"{rec['dy'] * 1000:+.1f}) mm {np.degrees(rec['dyaw']):+.2f} deg, object ("
               + ("?" if oxy is None else f"{oxy[0]:.4f}, {oxy[1]:.4f}") + ")" + ("" if res else f" REFUSED: {res.reason}"))
        if not res:
            raise StepFailed(f"cannot re-centre: {res.reason}")
        return False


PALM_HEIGHT_TOL_M = 0.001          # the palm-stop crouch fits one object height (robot.yaml claw.palm_stop)


class PalmStopCheck(Step):
    """Flag claw_palm_stop: the palm-stop crouch was set for ONE object height (robot.yaml claw.palm_stop.object_height_m,
    the 40 mm test box). Any other height, or an unknown one, would put the palm too high (no stop) or press the object
    into the floor: refuse the palm-stop grasp before anything moves, with the reason (never a silent wrong crouch)."""
    name: str = "palm-stop object height check"

    def __init__(self, obj_name, obj_height_m):
        self.obj_name, self.h = obj_name, obj_height_m

    def start(self, c):
        r = c.mm.robot
        rc = getattr(r, "rcfg", None) or getattr(r, "cfg", None) or {}
        want = rc["claw"]["palm_stop"]["object_height_m"]
        if self.h is None:
            raise StepFailed(f"palm stop is set for a {want * 1000:.0f} mm tall object and the height of "
                             f"{self.obj_name} is unknown: refusing the palm-stop grasp")
        if abs(self.h - want) > PALM_HEIGHT_TOL_M:
            raise StepFailed(f"palm stop is set for a {want * 1000:.0f} mm tall object; {self.obj_name} is "
                             f"{self.h * 1000:.0f} mm: refusing the palm-stop grasp (that height needs its own crouch)")
        return Result(True)

    def done(self, c):
        return True


class LowerToPalm(Step):
    """Flag claw_palm_stop: after the re-centre (done at the robot.yaml claw.palm_stop.crouch height, palm
    recentre_gap_m over the box so the body never rests on it while the legs shift it: INC-2026-11-29-12), lower the
    body by palm_stop.final_lower_m with every foot planted (IK, no shift, no rotation), so the palm ends palm_gap_m
    over the box top before the close."""
    name: str = "lower to the palm"
    timeout_s: float = 4.0

    def start(self, c):
        r = c.mm.robot
        dz = r.rcfg["claw"]["palm_stop"]["final_lower_m"] if hasattr(r, "rcfg") else \
            r.cfg["claw"]["palm_stop"]["final_lower_m"]
        res = r.shift_body(0.0, 0.0, dz=float(dz))
        if not res:
            raise StepFailed(f"cannot lower to the palm: {res.reason}")
        return Result(True)

    def done(self, c):
        return not c.mm.robot.state().legs_moving


# ------------------------------------------------------------------ executor
@dataclass
class Mission:
    ctx: Ctx
    steps: list = field(default_factory=list)
    flag: str = ""
    i: int = -1
    status: str = "idle"            # idle | running | done | failed | aborted
    reason: str = ""
    log: list = field(default_factory=list)
    _t0: float = 0.0

    def start(self) -> Result:
        mm = self.ctx.mm
        need = (self.flag,) if isinstance(self.flag, str) else tuple(self.flag)
        off = [f for f in need if f and not mm.flags.get(f)]
        if off:
            self.status, self.reason = "failed", f"flag {', '.join(off)} is off"
            return Result(False, reason=self.reason)
        self.status = "running"
        self._next()
        return Result(True)

    def _note(self, text):
        self.log.append((round(self.ctx.t, 2), text))

    def _next(self):
        self.i += 1
        if self.i >= len(self.steps):
            self.status = "done"
            self._note("mission done")
            return
        st = self.steps[self.i]
        self._t0 = self.ctx.t
        self._note(f"start: {st.name}")
        try:                                 # the first step starts from Mission.start(), outside tick's handler
            r = st.start(self.ctx)
        except StepFailed as e:
            self._fail(f"{st.name}: {e}")
            return
        if not r:
            self._fail(f"{st.name}: refused: {r.reason}")

    def _fail(self, why):
        self.status, self.reason = "failed", why
        self._note(f"FAILED: {why}")
        mm = self.ctx.mm
        if mm.mode in (Mode.TAKEOFF, Mode.FLYING, Mode.LANDING):
            mm.abort()                       # never leave it hanging in the air: emergency descent

    def abort(self, why="abort requested"):
        if self.status == "running":
            self.status, self.reason = "aborted", why
            self._note(f"ABORT: {why}")
            self.ctx.mm.abort()

    def tick(self, dt):
        self.ctx.t += dt
        if self.status != "running":
            return
        st = self.steps[self.i]
        cl = self.ctx.claw
        if cl is not None and cl.state == "lost":
            self._fail(f"{st.name}: object lost from the claw")
            return
        try:
            if st.done(self.ctx):
                self._note(f"done: {st.name}")
                self._next()
            elif self.ctx.t - self._t0 > st.timeout_s:
                self._fail(f"{st.name}: timeout {st.timeout_s:.0f} s")
        except StepFailed as e:
            self._fail(f"{st.name}: {e}")

    @property
    def finished(self):
        return self.status in ("done", "failed", "aborted")


@dataclass
class RouteLeg:
    goal: tuple                     # (x, y) ground goal
    info: LegInfo


class RouteMission(Mission):
    """Steps are planned one leg at a time, with the decision made at the start of the leg (battery NOW)."""

    def __init__(self, ctx: Ctx, legs: list, flag="mode_switch_mission"):
        super().__init__(ctx, [], flag)
        self.legs = list(legs)
        self.decisions: list = []

    def _plan_leg(self) -> bool:
        if not self.legs:
            return False
        leg = self.legs.pop(0)
        mm = self.ctx.mm
        d = decide(leg.info, mm.robot.state(), mm.cfg, mm.flags, mm.rcfg)
        self.decisions.append(d)
        self._note(f"decision: {d.mode} ({'; '.join(d.reasons)})")
        gx, gy = leg.goal
        if d.mode == "walk":
            self.steps += [WalkTo(gx, gy)]
        elif d.mode == "fly":
            self.steps += [WaitStable(), Takeoff(d.cruise_alt_m), FlyTo(gx, gy, d.cruise_alt_m), Land(gx, gy)]
        else:
            self._fail("refused: " + "; ".join(d.reasons))
            return False
        return True

    def start(self):
        mm = self.ctx.mm
        if not mm.flags.get(self.flag):
            self.status, self.reason = "failed", f"flag {self.flag} is off"
            return Result(False, reason=self.reason)
        self.status = "running"
        if self._plan_leg():
            self._next()
        return Result(self.status == "running", reason=self.reason)

    def _next(self):
        if self.i + 1 >= len(self.steps) and self.status == "running":
            if not self._plan_leg():
                if self.status == "running":
                    self.i = len(self.steps)
                    self.status = "done"
                    self._note("mission done")
                return
        super()._next()


CLAW_MISSION_FLAGS = ("flight_enabled", "claw_controller", "carry_in_flight", "straddle_grasp")


def claw_mission(ctx: Ctx, obj_name: str, obj_xy: tuple, home_xy: tuple, alt: float = 0.6,
                 obj_height_m: float | None = None) -> Mission:
    """fly to the object -> land over it -> crouch -> close (secured) -> legs to the landing pose -> take off ->
    fly back -> land -> release -> stand. The takeoff with the object passes the manager's payload checks
    (<= 100 g, carry_in_flight, grip confirmed = claw.secured) or the mission fails on the ground."""
    ox, oy = obj_xy
    hx, hy = home_xy
    steps = [WaitStable(), ClawCmd("open"), Takeoff(alt), FlyTo(ox, oy, alt)]
    if ctx.mm.flags.get("claw_palm_stop"):            # refuse before anything moves (the crouch fits one object height)
        steps.insert(0, PalmStopCheck(obj_name, obj_height_m))
    if ctx.mm.flags.get("belly_camera"):
        steps.append(Locate(obj_name))           # the expected position only brings the camera over the object
    steps += [Land(ox, oy, straddle=obj_name), Legs("crouch")]
    if ctx.mm.flags.get("claw_recentre"):
        steps.append(Recentre())
    if ctx.mm.flags.get("claw_palm_stop"):
        steps.append(LowerToPalm())
    if ctx.mm.flags.get("claw_recentre"):              # the object position is known: last check before the close
        steps.append(PreCloseCheck())
    steps += [ClawCmd("close"), Legs("land"), WaitStable(), Takeoff(alt), FlyTo(hx, hy, alt),
              Land(hx, hy), ClawCmd("release"), Legs("stand")]
    return Mission(ctx, steps, CLAW_MISSION_FLAGS)
