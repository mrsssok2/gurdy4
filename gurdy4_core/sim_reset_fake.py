"""FakeGz: an in-memory stand-in for Gazebo to test the reset harness logic (seconds). It keeps model poses, leg joints,
pause / flight / claw state and a fake wall clock with per-call costs, and it can inject faults:
  fail_set_pose: the next N set_pose calls fail      fail_reset / fail_respawn: those calls are refused
  fallen():   the robot is tipped over with bent joints (set_pose fixes the pose, not the joints: MODEL_RESET does)
  knock(name): an object is moved away from its start pose (unlisted objects need MODEL_RESET)
  jam_legs:   the leg controller ignores commands until a RESPAWN (dead controller)
Physics shortcut in step(): un-paused and not flying, the robot drops to the surface under it; a drop > 0.3 m tips it
over. A held object follows the claw only if the claw is closed. Costs are ESTIMATES for the timing logic, not
measured Gazebo numbers."""
from __future__ import annotations

import math

from .sim_reset import STAND_Z, Backend

COST = {"pause": 0.02, "set_pose": 0.06, "reset_models": 0.8, "respawn": 3.0, "ros": 0.01}
LEG_JOINTS = [f"{j}_{i}" for i in range(4) for j in ("hip_yaw", "hip_pitch", "knee")]


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class FakeGz(Backend):
    def __init__(self, objects: dict, surfaces=None, robot="gurdy4", session_sensors=(), clock=None):
        self.world, self.robot, self.session_sensors = "lab4_air", robot, tuple(session_sensors)
        self.clock = clock or FakeClock()
        self._init = {k: tuple(v) for k, v in objects.items()}
        self._init_robot = (0.0, 0.0, STAND_Z, 0.0)
        self.surfaces = surfaces or (lambda x, y: 0.0)      # surface height under (x, y)
        self.calls: list = []
        self.fail_set_pose = 0
        self.fail_reset = self.fail_respawn = False
        self.jam_legs = False
        self._reset_state()

    def _reset_state(self):
        self.models = {k: [v[0], v[1], v[2], 0.0, 0.0, v[3]] for k, v in self._init.items()}
        x, y, z, yaw = self._init_robot
        self.models[self.robot] = [x, y, z, 0.0, 0.0, yaw]
        self.joints = {j: 0.0 for j in LEG_JOINTS}
        self.paused = False
        self.flight = False
        self.claw_closed = False
        self.held = None
        self.speed = 0.0

    def _cost(self, kind, *a):
        self.calls.append((kind, *a))
        self.clock.t += COST[kind if kind in COST else "ros"]

    # ---- faults
    def fallen(self):
        r = self.models[self.robot]
        r[3], r[2] = 1.2, 0.08
        self.joints = {j: (0.9 if "knee" in j else -0.7) for j in LEG_JOINTS}

    def knock(self, name, dx=0.3):
        self.models[name][0] += dx

    # ---- Backend
    def pause(self, on):
        self._cost("pause", on)
        self.paused = on
        return True

    def set_pose(self, name, x, y, z, yaw):
        self._cost("set_pose", name)
        if self.fail_set_pose > 0:
            self.fail_set_pose -= 1
            return False
        m = self.models[name]
        m[:] = [x, y, z, 0.0, 0.0, yaw]
        if name == self.held:
            self.held = None
        return True

    def get_pose(self, name):
        m = self.models.get(name)
        return tuple(m) if m else None

    def get_speed(self, name):
        return self.speed if name == self.robot else 0.0

    def reset_models(self):
        self._cost("reset_models")
        if self.fail_reset:
            return False
        jam = self.jam_legs
        self._reset_state()
        self.jam_legs = jam                     # a dead controller survives a model reset
        return True

    def respawn_robot(self):
        self._cost("respawn")
        if self.fail_respawn:
            return False
        x, y, z, yaw = self._init_robot
        self.models[self.robot] = [x, y, z, 0.0, 0.0, yaw]
        self.joints = {j: 0.0 for j in LEG_JOINTS}
        self.jam_legs = False
        self.flight = self.claw_closed = False
        return True

    def joint_positions(self):
        return dict(self.joints)

    def set_leg_pose(self, pose):
        self._cost("legs", tuple(pose))
        if self.jam_legs:
            return False
        for j in LEG_JOINTS:
            self.joints[j] = pose[{"hip_yaw": 0, "hip_pitch": 1, "knee": 2}[j.rsplit("_", 1)[0]]]
        return True

    def enable_flight(self, on):
        self._cost("flight", on)
        self.flight = on
        return True

    def set_claw(self, closed):
        self._cost("claw", closed)
        self.claw_closed = closed
        if closed:
            tx, ty, tz = self.claw_tcp()
            for k, m in self.models.items():
                if k != self.robot and math.hypot(m[0] - tx, m[1] - ty) < 0.03 and abs(m[2] - tz) < 0.05:
                    self.held = k
        else:
            self.held = None
        return True

    def step(self, sim_s):
        self.calls.append(("step", sim_s))
        self.clock.t += sim_s
        if self.paused:
            return
        r = self.models[self.robot]
        if not self.flight:
            ground = self.surfaces(r[0], r[1]) + STAND_Z
            if r[2] > ground + 0.3:
                r[3] = 1.2                                  # dropped from height: tipped over
            r[2] = ground if r[3] == 0.0 else 0.08
        for k, m in self.models.items():
            if k == self.robot:
                continue
            if k == self.held and self.claw_closed:
                tx, ty, tz = self.claw_tcp()
                m[0], m[1], m[2] = tx, ty, tz
            elif m[2] > self.surfaces(m[0], m[1]) + 0.2 and k not in self._init_on_platform():
                m[2] = self.surfaces(m[0], m[1]) + 0.03     # unsupported: falls

    def _init_on_platform(self):
        return {k for k, v in self._init.items() if v[2] > 0.2}

    def initial_poses(self):
        return {k: v for k, v in self._init.items()}

    def claw_tcp(self):
        r = self.models[self.robot]
        return (r[0], r[1], r[2] - 0.11)
