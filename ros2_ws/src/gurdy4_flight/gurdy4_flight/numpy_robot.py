"""NumpyRobot: the mode manager's robot backend (same calls as gurdy4_modes.mock.MockRobot) on the numpy rigid-body
flight model, with the belly claw and one graspable object. Offline stand-in for Gazebo: flight physics, payload
mass and battery are modelled; walking, leg kinematics and grasp contact are NOT (see the limits below).

Layers, as they will be split on the real stack:
  ModeManager.set_velocity(world v)  ->  flight-node velocity layer (here: v_cmd + integral of the velocity error,
  only while airborne)  ->  heading-frame twist  ->  VelocityController (the gz MulticopterVelocityControl stand-in)
  -> mixer -> QuadModel.
The velocity integrator is needed because the plugin's velocity loop has none: without it a hover with an object
sinks at about 0.18 m/s (100 g, kv_z 5.5) and the manager's "arrived" check never passes (test_numpy_missions).

Limits (honest): leg poses only change a flag after leg_move_s (the physics keeps the land-pose inertia; crouch
height is not modelled); walking is kinematic (the body slides at the walk speed); the object is attached to the
physics when the claw reports secured (mass at the claw), no contact grasp; the claw plant is MockClawPlant.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT, ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_modes.state import RobotState, stand_power_w, walk_power_w  # noqa: E402
from gurdy4_walk.claw import Claw, MockClawPlant  # noqa: E402
from gurdy4_walk.leg_sequence import LegSequence  # noqa: E402

from .control import VelocityController, WindObserver, load_gains, vel_integrator_step  # noqa: E402
from .quad_model import QuadModel, make_params  # noqa: E402


class GraspObject:
    def __init__(self, name, x, y, width_m, height_m, mass_kg, perceived_mass_kg=None):
        self.name, self.x, self.y = name, x, y
        self.width, self.height, self.mass = width_m, height_m, mass_kg
        self.perceived = mass_kg if perceived_mass_kg is None else perceived_mass_kg     # class mass table (YOLO)
        self.held = False
        self.dropped_in_air = False


class NumpyRobot:
    def __init__(self, robot_cfg, modes_cfg, flags, world=None, x=0.0, y=0.0, battery_pct=100.0, obj=None,
                 ki_v=1.5, dt=0.002, noise_v=0.0, seed=0):
        self.cfg, self.world, self.obj = robot_cfg, world, obj
        self.vg, _ = load_gains()
        self.P0 = make_params("land", robot_cfg=robot_cfg)
        self.m = QuadModel(self.P0, p0=(x, y, None), soc0=battery_pct / 100.0)
        self.vc = VelocityController(self.P0, self.vg)
        self.dt, self.div = dt, 2
        self.armed = False
        self.ctrl = False
        self.cmd = np.zeros(3)
        self.vi = np.zeros(3)
        self.ki_v = ki_v
        self.walk_cmd = (0.0, 0.0)
        self.leg_pose, self.legs_moving, self.leg_move_s, self._leg_t = "stand", False, 0.6, 0.0
        self.f = np.zeros(4)
        self.log: list = []
        self.rng = np.random.default_rng(seed)
        self.noise_v = noise_v
        self._k = 0
        self.t = 0.0
        # metrics
        self.max_tilt_air = 0.0
        self.touchdowns: list = []           # vz at first foot contact after being airborne
        self._air = False
        self.max_grip_force = 0.0
        self.min_battery = battery_pct
        self.plant = MockClawPlant(max_opening=robot_cfg["claw"]["max_opening"], reach_ok=self._reach_ok)
        if obj is not None:
            self.plant.place_object(obj.width)
        self.claw = Claw(self.plant, modes_cfg, robot_cfg, flags)
        self.flags, self.mcfg = flags, modes_cfg
        self.q = [list(robot_cfg["legs"]["poses"]["stand"]) for _ in range(robot_cfg["legs"]["count"])]
        self.q_cmd = [list(q) for q in self.q]
        self.seq = None
        self.joint_rate = 2.0              # rad/s joint tracking (servo stand-in; the leg kinematics are not physics here)
        self.vision = None
        if flags.get("belly_camera") and obj is not None:
            # offline belly camera: frames rendered from the TRUE state by gurdy4_walk/box_vision_sim.py at 10 Hz,
            # the robot only uses what the detector makes of them (object_xy, "object seen")
            from gurdy4_walk.box_vision import BoxDetector, VisionTracker
            self.vision = VisionTracker(BoxDetector(robot_cfg, modes_cfg.get("vision"), (obj.width, obj.width, obj.height)))
            self._cam_next = 0.0
            self._cam_rng = np.random.default_rng(seed + 7)
            # simulated camera latency (tests; 0 = none): a frame rendered at t arrives at t + cam_lag_s and is projected
            # with the pose at its capture time from a PoseBuffer, as the Gazebo backend does ("capture"), or with the
            # pose at arrival ("arrival" = the old Gazebo pairing, INC-2026-11-29-04)
            from gurdy4_flight.pose_buffer import PoseBuffer
            self.cam_lag_s, self.cam_pairing = 0.0, "capture"
            self._cam_poses, self._cam_queue = PoseBuffer(), []
            self.plant.object_seen = lambda: self.vision.seen(self.t, (float(self.m.p[0]), float(self.m.p[1])))

    # ------------------------------------------------------------------ claw geometry
    def _reach_ok(self):
        o = self.obj
        if o is None or o.held:
            return o is not None and o.held
        p = self.m.p
        tol = (self.cfg["claw"]["max_opening"] - o.width) / 2.0
        if not (self.leg_pose == "crouch" and not self.legs_moving and self.m.contacts.sum() == 4
                and math.hypot(o.x - p[0], o.y - p[1]) < tol):
            return False
        # body height of the commanded crouch from the URDF (this rigid-body model keeps its feet at one pose, so its
        # own height does not follow the legs); the same function the Gazebo backend uses
        if getattr(self, "_crouch_h", None) is None:
            from gurdy4_flight.ros_robot import standing_heights
            self._crouch_h = standing_heights(self.cfg)["crouch"]
        return self.claw_heights_ok(self._crouch_h - getattr(self, "_lowered", 0.0), o.height)

    MIN_PAD_OVERLAP_M = 0.005

    def claw_heights_ok(self, body_z, obj_h):
        """Geometry of the close (body level): the finger tips above the floor and >= 5 mm below the object top, the
        palm (claw housing bottom) not below the object top (it would press the box into the floor). Catches a finger
        length / crouch mismatch offline (flag claw_palm_stop: 36 mm fingers, palm 2 mm over the 40 mm box)."""
        C = self.cfg["claw"]
        palm = body_z + C["mount_z"] - C["housing_height"]
        tip = palm - C["finger_length"]
        return 0.0 <= tip <= obj_h - self.MIN_PAD_OVERLAP_M and palm >= obj_h - 1e-4

    # ------------------------------------------------------------------ MockRobot interface
    def state(self) -> RobotState:
        m = self.m
        r, pi, _ = m.euler()
        # "lost" still counts as holding with the believed mass and an UNCONFIRMED grip, so the manager's grip-lost rule
        # fires. (First version required plant.in_grip: after a slip the robot looked empty and kept flying; found by
        # test_grader_catches_a_drop_in_the_air.)
        holding = self.obj is not None and (self.claw.state in ("holding", "lost")
                                             or (self.claw.state == "closing" and self.plant.in_grip))
        return RobotState(
            t=self.t, x=float(m.p[0]), y=float(m.p[1]), z=max(0.0, m.feet_height() if m.contacts.sum() < 4 else 0.0),
            vx=float(m.v[0]) if self.armed else self.walk_cmd[0], vy=float(m.v[1]) if self.armed else self.walk_cmd[1],
            vz=float(m.v[2]) if self.armed or m.contacts.sum() < 4 else 0.0, roll=r, pitch=pi,
            feet_contact=int(m.contacts.sum()), battery_pct=100.0 * m.soc,
            payload_kg=self.obj.perceived if (holding and self.obj) else 0.0,
            grip_confirmed=self.claw.secured, armed=self.armed, leg_pose=self.leg_pose,
            legs_moving=self.legs_moving, holding=holding,
            held=((self._grasp_xy[0], self._grasp_xy[1], self.obj.width / 2 * 1.42, self.obj.height)
                  if (self.obj is not None and self.obj.held and self.claw.secured
                      and getattr(self, "_grasp_xy", None) is not None) else None))

    def arm(self):
        self.armed = True
        self.log.append("arm")

    def disarm(self):
        self._wo = None                                  # flag wind_hold: a new wind estimate for the next flight
        self.armed, self.ctrl = False, False
        self.vc.enable(False)
        self.cmd[:] = 0.0
        self.f = np.zeros(4)
        self.log.append("disarm")

    def enable_flight_controller(self, on):
        self.ctrl = bool(on and self.armed)
        self.vc.enable(self.ctrl)
        self.vi[:] = 0.0
        self.log.append(f"controller {'on' if on else 'off'}")

    def flight_settled(self, drive_max: float) -> bool:
        """The velocity integrator is at rest (same rule as the Gazebo backend)."""
        return getattr(self, "vi_drive", 0.0) <= drive_max and not getattr(self, "vi_sat", False)

    def set_velocity(self, vx, vy, vz):
        self.cmd = np.array([vx, vy, vz], float)

    def walk(self, vx, vy):
        self.walk_cmd = (vx, vy)

    def set_leg_pose(self, name):
        if self.seq is not None and name == self.leg_pose and not self.seq.fault:
            return          # already sequencing to this pose (do not re-plan from a mid-phase state)
        tgt = [list(self.cfg["legs"]["poses"][name]) for _ in range(self.cfg["legs"]["count"])]
        if self.flags.get("leg_step_sequence"):
            self.seq = LegSequence(self.q, tgt, self.cfg["legs"]["angles_deg"], self.mcfg.get("leg_sequence"),
                                   kin=self._kin())
            self.legs_moving = True
        elif name != self.leg_pose or self.legs_moving:
            self.legs_moving, self._leg_t = True, self.leg_move_s
            self.q_cmd = tgt
        self.leg_pose = name
        self._lowered = 0.0
        self.log.append(f"legs {name}")

    def yaw(self):
        return float(math.atan2(self.m.R[1, 0], self.m.R[0, 0]))

    def object_yaw(self):
        """Offline: the box is spawned square (yaw 0)."""
        return 0.0 if self.obj is not None else None

    def object_xy(self):
        """What the robot believes: the belly camera's estimate (flag belly_camera) or, without it, the known position."""
        if self.vision is not None:
            if self.obj.held:
                return (float(self.m.p[0]), float(self.m.p[1]))
            return self.vision.object_xy()
        return self.gt_object_xy()

    def gt_object_xy(self):
        """Ground truth (grading only)."""
        o = self.obj
        if o is None:
            return None
        return (float(self.m.p[0]), float(self.m.p[1])) if o.held else (o.x, o.y)

    def shift_body(self, dx, dy, dyaw=0.0, dz=0.0):
        """Offline stand-in: the leg kinematics are not physics here, so the body is moved kinematically (the IK
        feasibility is checked with the same shift_targets as in Gazebo; dz is a feasibility check only: this rigid
        model keeps its height)."""
        from gurdy4_modes.state import Code, Result
        from gurdy4_walk.recentre import shift_targets
        _, fault = shift_targets(self._kin(), self.q, (dx, dy), dyaw=dyaw, dz=dz)
        if fault:
            return Result(False, Code.WRONG_MODE, fault)
        c, s = math.cos(self.yaw()), math.sin(self.yaw())
        self.m.p[0] += c * dx - s * dy
        self.m.p[1] += s * dx + c * dy
        self._lowered = getattr(self, "_lowered", 0.0) + float(dz)     # LowerToPalm (flag claw_palm_stop)
        if dyaw:
            cz, sz = math.cos(dyaw), math.sin(dyaw)
            self.m.R = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]]) @ self.m.R
        self.legs_moving, self._leg_t = True, 0.4
        return Result(True)

    def _kin(self):
        if getattr(self, "_legkin", None) is None:
            from gurdy4_core.leg_load import LegKin
            from gurdy4_core.urdf_model import URDFModel
            self._legkin = LegKin(URDFModel.from_xacro(), self.cfg["legs"]["count"])
        return self._legkin

    # ------------------------------------------------------------------ simulation
    def _attach(self, on):
        o = self.obj
        if on and not o.held:
            o.held = True
            self._grasp_xy = (float(self.m.p[0]), float(self.m.p[1]))      # claw position at the secured grasp
            self.m.P = make_params("land", payload_kg=o.mass, robot_cfg=self.cfg)
            # the world-model entry stays where the object lay (as in the Gazebo backend); the takeoff check
            # excludes it through RobotState.held instead
            self.log.append(f"object {o.name} attached ({o.mass * 1000:.0f} g)")
        elif not on and o.held:
            o.held = False
            o.x, o.y = float(self.m.p[0]), float(self.m.p[1])
            if self.m.contacts.sum() < 4:
                o.dropped_in_air = True
            self.m.P = self.P0
            if self.world is not None:
                from gurdy4_modes.mock import Obstacle
                self.world.obstacles = [w for w in self.world.obstacles if w.name != o.name]
                self.world.obstacles.append(Obstacle(o.x, o.y, o.width / 2 * 1.42, o.height, o.name))
            self.plant.remove_object() if o.dropped_in_air else None
            self.log.append(f"object {o.name} released at ({o.x:.2f}, {o.y:.2f})")

    def step(self, dt):
        n = max(1, int(round(dt / self.dt)))
        for _ in range(n):
            self._substep(self.dt)
        if self.vision is not None:
            self._cam_poses.add(self.t, self._pose()[0], self._pose()[1])
            if self.t >= self._cam_next:
                self._cam_next = self.t + 0.1
                self._camera_frame()
            while self._cam_queue and self._cam_queue[0][0] + self.cam_lag_s <= self.t + 1e-9:
                t_cap, img = self._cam_queue.pop(0)
                pose = self._cam_poses.at(t_cap) if self.cam_pairing == "capture" else self._pose()
                if pose is None:
                    self.vision.n_skipped += 1
                    continue
                self.vision.lags.append(self.t - t_cap)
                self.vision.update(img, pose[0], pose[1], (0.0, 0.0), t_cap)

    def _pose(self):
        m = self.m
        r, p_, _ = m.euler()
        return (float(m.p[0]), float(m.p[1]), float(m.p[2])), (r, p_, self.yaw())

    def landing_frame(self):
        """Flag vlm_landing_check: a belly-camera frame NOW from the offline renderer (the object box if any; hazards
        that only exist in Gazebo are not drawn: offline runs use a ground-truth witness, never a VLM)."""
        from gurdy4_walk.box_vision_sim import render
        o, m = self.obj, self.m
        xyz, rpy = self._pose()
        box = None
        if o is not None:
            bx, by = (float(m.p[0]), float(m.p[1])) if o.held else (o.x, o.y)
            box = dict(x=bx, y=by, yaw=0.0, size=(o.width, o.width, o.height))
        opening = getattr(getattr(self, "plant", None), "o", 0.09)
        return {"t": self.t, "now": self.t, "rgb": render(self.cfg, xyz, rpy, box, opening=opening, noise=0.0),
                "xyz": xyz, "rpy": rpy, "opening": opening}

    def _camera_frame(self):
        from gurdy4_walk.box_vision_sim import render
        o, m = self.obj, self.m
        r, p_, _ = m.euler()
        rpy = (r, p_, self.yaw())
        box = (dict(x=float(m.p[0]), y=float(m.p[1]), yaw=0.0, size=(o.width, o.width, o.height)) if o.held
               else dict(x=o.x, y=o.y, yaw=0.0, size=(o.width, o.width, o.height)))
        img = render(self.cfg, (float(m.p[0]), float(m.p[1]), float(m.p[2])), rpy, box, opening=self.plant.o,
                     rng=self._cam_rng)
        self._cam_queue.append((self.t, img))     # delivered in step() after cam_lag_s

    def _wind_hold(self, v_meas, dt):
        """Flag wind_hold: wind feed-forward (control.WindObserver) + the velocity integrator for what is left, with
        anti-windup: clipped at the plugin's authority (m max_lin_acc / kv, xy) and frozen in an axis whose plugin
        acceleration is saturated. Ground contact resets the observer (the feet forces are not wind)."""
        m = self.m
        if getattr(self, "_wo", None) is None:
            self._wo = WindObserver(m.P.mass, self.vg.velocity, self.vg.max_lin_acc)
        if m.contacts.sum() > 0:
            # feet touching: the contact forces are not wind, so the estimate is HELD (not updated). It was reset here
            # first, which dropped the wind compensation at the first foot contact of a windy landing: the robot was
            # pushed 10 cm off and the landing timed out (wind bench, 6 m/s). Reset on disarm.
            ff = np.clip(-self._wo.d / self._wo.kv, -self._wo.lim, self._wo.lim)
        else:
            ff = self._wo.update(v_meas, m.R, dt, mass=m.P.mass)
        lim = np.array([*self._wo.lim, 0.5])
        vw = self.cmd + self.vi + np.array([ff[0], ff[1], 0.0])
        a_cmd = np.array(self.vg.velocity) * (vw - v_meas) / m.P.mass
        free = np.abs(a_cmd) < np.array(self.vg.max_lin_acc)
        if m.contacts.sum() == 0:
            self.vi = np.clip(self.vi + self.ki_v * (self.cmd - v_meas) * dt * free, -lim, lim)
        return self.cmd + self.vi + np.array([ff[0], ff[1], 0.0])

    def _substep(self, dt):
        m = self.m
        self.t += dt
        if self.seq is not None:
            if self._k % 5 == 0:
                self.q_cmd = self.seq.update(dt * 5, self.q)
                if self.seq.done:
                    self.legs_moving = False
                    self.log.append("leg sequence done: " + "; ".join(self.seq.log[-2:]))
                    self.seq = None
        elif self.legs_moving:
            self._leg_t -= dt
            if self._leg_t <= 0:
                self.legs_moving = False
        step = self.joint_rate * dt
        self.q = [[q + max(-step, min(step, c - q)) for q, c in zip(ql, cl)] for ql, cl in zip(self.q, self.q_cmd)]
        # claw at 100 Hz
        if self._k % 5 == 0:
            self.claw.update(dt * 5)
            self.plant.step(dt * 5)
            self.max_grip_force = max(self.max_grip_force, self.plant.force())
            if self.obj is not None:
                if self.claw.secured and not self.obj.held:
                    self._attach(True)
                elif self.obj.held and self.claw.state in ("opening", "open", "lost"):
                    self._attach(False)
        airborne_ctrl = self.ctrl and self.armed
        if self._k % self.div == 0:
            if airborne_ctrl:
                v_meas = m.v + (self.rng.normal(0, self.noise_v, 3) if self.noise_v else 0.0)
                if self.flags.get("wind_hold"):
                    vw = self._wind_hold(v_meas, dt * self.div)
                else:
                    if m.contacts.sum() == 0:           # integrate only in the air (on the ground it would wind up)
                        # anti-windup, the same law as the Gazebo backend (INC-2026-11-29-06)
                        sp = self.cfg["speeds"]
                        self.vi, self.vi_drive, self.vi_sat = vel_integrator_step(
                            self.vi, self.cmd, m.v, dt * self.div, math.atan2(m.R[1, 0], m.R[0, 0]), self.vg.velocity,
                            m.P.mass, self.vg.max_lin_acc, (sp["fly_mps"], sp["fly_mps"], sp["climb_mps"]), ki=self.ki_v,
                            desaturate=bool(self.flags.get("vi_desaturate")))
                    else:
                        self.vi_drive, self.vi_sat = 0.0, False
                    vw = self.cmd + self.vi
                yaw = math.atan2(m.R[1, 0], m.R[0, 0])
                c, s = math.cos(yaw), math.sin(yaw)
                self.vc.command(c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1], vw[2])
                self.f = self.vc.update((m.p, v_meas, m.R, m.w), dt * self.div, m.thrust_max_now())
            else:
                self.f = np.zeros(4)
        if not airborne_ctrl and m.contacts.sum() == 4 and any(self.walk_cmd):
            vmax = self.cfg["speeds"]["walk_mps"]
            vx, vy = self.walk_cmd
            nn = math.hypot(vx, vy)
            if nn > vmax:
                vx, vy = vx * vmax / nn, vy * vmax / nn
            m.p[0] += vx * dt
            m.p[1] += vy * dt
        m.step(dt, self.f)
        if not airborne_ctrl:                        # servo power on the ground (the model counts avionics only)
            extra = (walk_power_w(self.cfg) if any(self.walk_cmd) else stand_power_w(self.cfg)) - self.cfg["power"]["avionics_w"]
            m.soc = max(0.0, m.soc - extra * dt / (m.P.battery_wh * 3600.0))
        nc = m.contacts.sum()
        if nc == 0 and m.feet_height() > 0.05:
            self._air = True
            self.max_tilt_air = max(self.max_tilt_air, m.tilt_deg())
        elif nc > 0 and self._air:
            self._air = False
            self.touchdowns.append(float(m.v[2]))
        if self.obj is not None and self.obj.held and self.claw.state == "lost" and nc < 4:
            self.obj.dropped_in_air = True
        self.min_battery = min(self.min_battery, 100.0 * m.soc)
        self._k += 1
