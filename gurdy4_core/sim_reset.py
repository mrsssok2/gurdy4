"""World-reset harness: put the sim into an episode's start state WITHOUT relaunching Gazebo (CLAUDE.md efficiency rule).

Escalation ladder (the cheapest level that verifies wins):
  1. TELEPORT     pause, set_pose(robot + listed objects), un-pause, settle.     target <= 1.5 s incl. ~1 s settle
  2. MODEL_RESET  WorldControl reset {model_only}: every model + joint back to its initial state
                  (sim time keeps running, so ROS TF / sim-time nodes are not disturbed), then TELEPORT.  target <= 3 s
  3. RESPAWN      remove the robot, create it again from robot_description (controllers re-spawn), TELEPORT.  target <= 8 s
  4. RELAUNCH     never done by the harness: it reports `needs_relaunch` with the reason, the runner decides.
                  Target: 0 relaunches per dev set. (A full relaunch is an ESTIMATED 40-60 s; measure in S2.)
Unverified (S2, first Gazebo day): WorldControl `reset {model_only: true}` behaviour in gz-sim 8, set_pose on a
tipped / moving robot (velocities are not zeroed by set_pose), create-from-topic for the respawn.
A full world reset {all} (resets sim time) is deliberately NOT on the ladder: time jumping back breaks TF buffers and
every use_sim_time node.

Verification after every level (read back, never assumed):
  * robot pose within 2 cm / 3 deg of the request; tilt < 5 deg for ground starts;
  * robot settled (|v| < 0.02 m/s) for ground starts; hover starts: altitude within 5 cm for 1 s;
  * leg joints within 0.05 rad of the requested pose (a fall can leave joints bent: then MODEL_RESET);
  * every ground-truth object either at its requested pose or at its initial pose (2 cm); a knocked, unlisted object
    triggers MODEL_RESET;
  * a held object follows the claw (z within 2 cm of the claw TCP).
Start states: standing on the floor or a platform (z = surface + stand height), hovering (pause -> set_pose ->
enable the velocity controller with a zero twist -> un-pause, so it never falls), holding an object (object
teleported between the open fingers, claw closed, grip verified).
Hooks run after every successful reset: mode manager -> STANDING (or FLYING for hover starts), simulated battery set,
per-episode flags, agent session cleared.

Backends: `GzCli` (the `gz` command line, the same calls Gurdy 3.0's grasp / incident runners use; NOT RUN yet: no
Gazebo today) and `gurdy4_core.sim_reset_fake.FakeGz` (tests: timings, faults, physics shortcuts).
"""
from __future__ import annotations

import json
import math
import subprocess
import time
from dataclasses import asdict, dataclass, field
from enum import IntEnum

STAND_Z = 0.164            # base_link height when standing in the `land` pose (check_description: body height land)
POS_TOL, YAW_TOL = 0.02, math.radians(3)
TILT_MAX = math.radians(5)
SETTLE_V, SETTLE_S = 0.02, 0.5
JOINT_TOL = 0.05
HOVER_TOL, HOVER_S = 0.05, 1.0
TARGET_S = {"teleport": 1.5, "model_reset": 3.0, "respawn": 8.0}   # wall s per level, INCLUDING the ~1 s settle


class Level(IntEnum):
    TELEPORT = 1
    MODEL_RESET = 2
    RESPAWN = 3
    RELAUNCH = 4


@dataclass
class EpisodeSpec:
    name: str
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    surface_z: float = 0.0                 # floor 0, shelf 1.0, table 0.75 (from the world ground truth)
    start: str = "standing"                # standing | hovering | holding
    hover_alt: float = 0.6                 # above the surface, for start = hovering
    hold: str | None = None                # object name, for start = holding
    objects: dict = field(default_factory=dict)   # name -> (x, y, z, yaw) overrides of the initial poses
    leg_pose: tuple = (0.0, 0.15, -0.15)   # `land` pose
    battery_pct: float = 100.0
    flags: dict = field(default_factory=dict)
    sensors: tuple = ()                    # "cameras", "lidar": must match the running session


@dataclass
class ResetReport:
    episode: str
    ok: bool
    level: int = 0
    tried: list = field(default_factory=list)      # [(level name, ok, seconds, why)]
    wall_s: float = 0.0
    within_target: bool = True
    needs_relaunch: str = ""
    checks: dict = field(default_factory=dict)

    def to_json(self):
        return json.dumps(asdict(self))


# ------------------------------------------------------------------ backend interface (GzCli / FakeGz implement it)
class Backend:
    world: str
    robot: str
    session_sensors: tuple

    def pause(self, on: bool) -> bool: ...
    def set_pose(self, name, x, y, z, yaw) -> bool: ...
    def get_pose(self, name): ...            # -> (x, y, z, roll, pitch, yaw) | None
    def get_speed(self, name) -> float: ...  # linear speed, m/s
    def reset_models(self) -> bool: ...
    def respawn_robot(self) -> bool: ...
    def joint_positions(self) -> dict: ...
    def set_leg_pose(self, pose) -> bool: ...
    def enable_flight(self, on: bool) -> bool: ...
    def set_claw(self, closed: bool) -> bool: ...
    def step(self, sim_s: float): ...        # let physics run (un-paused) for sim_s
    def initial_poses(self) -> dict: ...     # name -> (x, y, z, yaw) from the world file / ground truth
    def claw_tcp(self): ...                  # -> (x, y, z) of the claw TCP now


def _yaw_err(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


class ResetHarness:
    def __init__(self, backend: Backend, hooks=(), clock=time.monotonic, log_path=None):
        self.be, self.hooks, self.clock, self.log_path = backend, list(hooks), clock, log_path
        self.history: list[ResetReport] = []

    # ---------------------------------------------------------------- public
    def prepare(self, spec: EpisodeSpec, min_level: Level = Level.TELEPORT) -> ResetReport:
        rep = ResetReport(spec.name, False)
        t_all = self.clock()
        missing = set(spec.sensors) - set(self.be.session_sensors)
        if missing:
            rep.needs_relaunch = f"session launched without {sorted(missing)} (sensor config needs a relaunch; group episodes by sensors)"
            return self._done(rep, t_all)
        for level in (Level.TELEPORT, Level.MODEL_RESET, Level.RESPAWN):
            if level < min_level:
                continue
            t0 = self.clock()
            ok, why, checks = self._try(level, spec)
            dt = self.clock() - t0
            rep.tried.append((level.name.lower(), ok, round(dt, 3), why))
            rep.checks = checks
            if ok:
                rep.ok, rep.level = True, int(level)
                rep.within_target = dt <= TARGET_S[level.name.lower()]
                for h in self.hooks:
                    h(spec)
                return self._done(rep, t_all)
        rep.needs_relaunch = f"respawn did not verify: {rep.tried[-1][3]}"
        rep.level = int(Level.RELAUNCH)
        return self._done(rep, t_all)

    def summary(self) -> dict:
        h = self.history
        by = {}
        for r in h:
            by[r.level] = by.get(r.level, 0) + 1
        return {"episodes": len(h), "ok": sum(r.ok for r in h), "by_level": {Level(k).name.lower(): v for k, v in sorted(by.items()) if k},
                "relaunch_needed": sum(bool(r.needs_relaunch) for r in h),
                "mean_wall_s": round(sum(r.wall_s for r in h) / max(1, len(h)), 3),
                "over_target": sum(not r.within_target for r in h if r.ok)}

    # ---------------------------------------------------------------- internals
    def _done(self, rep, t_all):
        rep.wall_s = round(self.clock() - t_all, 3)
        self.history.append(rep)
        if self.log_path:
            with open(self.log_path, "a") as f:
                f.write(rep.to_json() + "\n")
        return rep

    def _try(self, level, spec):
        be = self.be
        if level == Level.MODEL_RESET and not be.reset_models():
            return False, "model reset refused", {}
        if level == Level.RESPAWN and not be.respawn_robot():
            return False, "respawn refused", {}
        be.pause(True)
        be.enable_flight(False)
        be.set_claw(False)
        be.set_leg_pose(spec.leg_pose)
        z = spec.surface_z + STAND_Z + (spec.hover_alt if spec.start == "hovering" else 0.0)
        if not be.set_pose(be.robot, spec.x, spec.y, z + (0.005 if spec.start != "hovering" else 0.0), spec.yaw):
            be.pause(False)
            return False, "set_pose(robot) failed", {}
        init = be.initial_poses()
        for name, pose in spec.objects.items():
            if not be.set_pose(name, *pose):
                be.pause(False)
                return False, f"set_pose({name}) failed", {}
        if spec.start == "holding":
            tx, ty, tz = be.claw_tcp()
            if not be.set_pose(spec.hold, tx, ty, tz + 0.02, spec.yaw):
                be.pause(False)
                return False, f"set_pose({spec.hold}) failed", {}
        if spec.start == "hovering":
            be.enable_flight(True)                   # zero twist, enabled BEFORE physics runs: it never drops
        be.pause(False)
        if spec.start == "holding":
            be.set_claw(True)
        be.step(HOVER_S if spec.start == "hovering" else SETTLE_S + 0.5)
        return self._verify(spec, z, init)

    def _verify(self, spec, z, init):
        be, checks = self.be, {}
        p = be.get_pose(be.robot)
        if p is None:
            return False, "robot missing", checks
        x, y, rz, roll, pitch, yaw = p
        checks["robot_pos_err"] = round(math.hypot(x - spec.x, y - spec.y), 4)
        checks["robot_z_err"] = round(abs(rz - z), 4)
        checks["tilt_deg"] = round(math.degrees(max(abs(roll), abs(pitch))), 2)
        if checks["robot_pos_err"] > POS_TOL or _yaw_err(yaw, spec.yaw) > YAW_TOL:
            return False, "robot pose off", checks
        if spec.start == "hovering":
            if checks["robot_z_err"] > HOVER_TOL:
                return False, "hover altitude off", checks
        else:
            if checks["robot_z_err"] > 0.03:
                return False, "robot not standing at the surface height", checks
            if max(abs(roll), abs(pitch)) > TILT_MAX:
                return False, "robot tilted", checks
            if be.get_speed(be.robot) > SETTLE_V:
                return False, "robot not settled", checks
        q = be.joint_positions()
        jerr = max([abs(a - b) for a, b in zip(sorted_joint_values(q), want_sequence(q, spec.leg_pose))] or [0.0])
        checks["joint_err"] = round(jerr, 4)
        if jerr > JOINT_TOL:
            return False, "leg joints off the requested pose", checks
        for name, ip in init.items():
            if name == spec.hold:
                continue
            want_p = spec.objects.get(name, ip)
            op = be.get_pose(name)
            if op is None:
                return False, f"{name} missing", checks
            if math.hypot(op[0] - want_p[0], op[1] - want_p[1]) > POS_TOL or abs(op[2] - want_p[2]) > POS_TOL:
                return False, f"{name} not at its start pose", checks
        if spec.start == "holding":
            tx, ty, tz = be.claw_tcp()
            op = be.get_pose(spec.hold)
            if op is None or abs(op[2] - tz) > 0.04 or math.hypot(op[0] - tx, op[1] - ty) > 0.03:
                return False, "held object not in the claw", checks
        return True, "", checks


def _leg_joint_names(q):
    return sorted(k for k in q if k.startswith(("hip_yaw_", "hip_pitch_", "knee_")))


def sorted_joint_values(q):
    return [q[k] for k in _leg_joint_names(q)]


def want_sequence(q, pose):
    idx = {"hip_yaw": 0, "hip_pitch": 1, "knee": 2}
    return [pose[idx[k.rsplit("_", 1)[0]]] for k in _leg_joint_names(q)]


# ------------------------------------------------------------------ real backend (NOT RUN: first use in stage S2)
class GzCli(Backend):
    """`gz` CLI calls (gz-sim 8 / Harmonic). Pose read-back from /world/W/dynamic_pose/info (protobuf text).
    Leg pose / flight enable / claw go through ROS (callables passed in by the S2 runner)."""

    def __init__(self, world, robot="gurdy4", session_sensors=(), ros=None, initial=None, timeout_ms=3000):
        self.world, self.robot, self.session_sensors = world, robot, tuple(session_sensors)
        self.ros = ros            # object with set_leg_pose / enable_flight / set_claw / joint_positions / claw_tcp / speed
        self._initial = initial or {}
        self.timeout_ms = timeout_ms

    def _svc(self, srv, reqtype, reptype, req):
        try:
            r = subprocess.run(["gz", "service", "-s", f"/world/{self.world}/{srv}", "--reqtype", reqtype, "--reptype", reptype,
                                "--timeout", str(self.timeout_ms), "--req", req], capture_output=True, text=True,
                               timeout=self.timeout_ms / 1000 + 5)
            return r.returncode == 0 and "true" in r.stdout.lower()
        except Exception:                                               # noqa: BLE001
            return False

    def pause(self, on):
        return self._svc("control", "gz.msgs.WorldControl", "gz.msgs.Boolean", f"pause: {str(on).lower()}")

    def set_pose(self, name, x, y, z, yaw):
        req = (f'name: "{name}" position {{x: {x:.4f} y: {y:.4f} z: {z:.4f}}} '
               f'orientation {{x: 0 y: 0 z: {math.sin(yaw / 2):.6f} w: {math.cos(yaw / 2):.6f}}}')
        return self._svc("set_pose", "gz.msgs.Pose", "gz.msgs.Boolean", req)

    def reset_models(self):
        return self._svc("control", "gz.msgs.WorldControl", "gz.msgs.Boolean", "reset {model_only: true}")

    def respawn_robot(self):
        if not self._svc("remove", "gz.msgs.Entity", "gz.msgs.Boolean", f'name: "{self.robot}" type: MODEL'):
            return False
        return self._svc("create", "gz.msgs.EntityFactory", "gz.msgs.Boolean",
                         f'name: "{self.robot}" topic: "/robot_description" pose {{position {{z: {STAND_Z + 0.01}}}}}')

    def get_pose(self, name):
        raise NotImplementedError("S2: parse /world/W/dynamic_pose/info (see Gurdy 3.0 scripts/grasp_test.py PoseStream)")

    def get_speed(self, name):
        return self.ros.speed(name)

    def joint_positions(self):
        return self.ros.joint_positions()

    def set_leg_pose(self, pose):
        return self.ros.set_leg_pose(pose)

    def enable_flight(self, on):
        return self.ros.enable_flight(on)

    def set_claw(self, closed):
        return self.ros.set_claw(closed)

    def step(self, sim_s):
        time.sleep(sim_s)                    # real-time; the runner can use sim-time waits instead

    def initial_poses(self):
        return dict(self._initial)

    def claw_tcp(self):
        return self.ros.claw_tcp()
