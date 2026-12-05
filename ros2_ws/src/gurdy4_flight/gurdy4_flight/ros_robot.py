"""RosRobot: the mode manager's robot backend in Gazebo (same calls as MockRobot / NumpyRobot). NOT RUN YET.

Topics (bridge.yaml, bridge_joints.yaml):
  sub /gurdy4/odom (base_link ground truth), /gurdy4/joint_states (joint_ctrl:=true), /box/odom (claw test object)
  pub /gurdy4/cmd_vel_air (Twist, heading frame) + /gurdy4/flight_enable (Bool) -> gz MulticopterVelocityControl
      /gurdy4/joint/<joint>/cmd (Float64) -> gz JointPositionController (legs, fingers; joint_ctrl:=true)
Stand-ins (honest; each is a Gazebo-day limit):
  * feet contact: no contact sensor; 4 feet = feet height (base z - this pose's standing height, URDF FK) < 1 cm and
    |vz| < 0.1 m/s, else 0;
  * walking: no gait exists (stage S4): WalkTo teleports (gz set_pose) to the goal, the mode still goes WALKING;
  * battery: simulated from the budget powers (Gazebo has none);
  * claw force: position error x the finger P gain, clipped at the controller's cmd_max (= the servo rating);
  * "object seen" (down camera): ground truth from /box/odom (cameras off for efficiency).
rigid_legs:=land (mode-switch test): leg poses are reported reached after leg_move_s (they cannot move).
"""
from __future__ import annotations

import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT, ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_modes.state import RobotState, hover_power_w, pct_of_battery, stand_power_w, walk_power_w  # noqa: E402
from gurdy4_walk.claw import Claw  # noqa: E402
from gurdy4_walk.leg_sequence import LegSequence  # noqa: E402

LEG_JOINTS = ("hip_yaw", "hip_pitch", "knee")
FINGER_P_GAIN = 500.0          # N/m, must match gurdy4.gazebo.xacro (finger JointPositionController p_gain)


def standing_heights(rcfg):
    """base_link height above the floor when standing level in each leg pose (URDF FK)."""
    from gurdy4_core.urdf_model import URDFModel, leg_q
    model = URDFModel.from_xacro()
    out = {}
    for name, pose in rcfg["legs"]["poses"].items():
        q = leg_q(pose, rcfg["legs"]["count"])
        out[name] = -min(model.point(f"foot_{i}", q)[2] for i in range(rcfg["legs"]["count"])) + rcfg["legs"]["foot_radius"]
    return out


class GzClawPlant:
    # The squeeze estimate (controller effort) is only valid while the fingers are NOT travelling. Free closing is
    # 0.20 m/s of opening (0.10 m/s per finger, Gazebo run 14:25); a gripped box settling changed the opening by
    # 0.3 mm in one 50 ms sample (6 mm/s). The first threshold (2 mm/s on one sample) called that "moving", read 0 N
    # and the claw declared the held box lost. 20 mm/s of OPENING rate separates travel from settling by 10x / 3x.
    MOVING_MPS = 0.02
    STARTUP_S = 0.15                  # after a new target the fingers have not started moving yet: effort != squeeze

    def __init__(self, robot):
        self.r = robot
        self.fmax = robot.rcfg["claw"]["grip_force_n"]
        self.q_cmd = robot.rcfg["claw"]["finger_travel"]
        self._last = None             # (t, ql, qr)
        self.speed = 1.0              # finger speed (m/s), from the joint states
        self._t_cmd = -1e9            # sim time of the last target change

    def sample(self):
        """Finger speed from successive joint states (called every robot step)."""
        ql, qr = self._q()
        t = self.r.s.t
        if self._last is not None and t > self._last[0]:
            dt = t - self._last[0]
            # travel = rate of change of the OPENING (ql + qr): what closing / slipping changes. Run 03:36: both fingers
            # slid TOGETHER (up to 64 mm/s each) while the opening stayed at exactly 50.0 mm on the clamped box; the
            # per-finger maximum read that as travel and zeroed the squeeze estimate (false "lost").
            self.speed = abs((ql + qr) - (self._last[1] + self._last[2])) / dt
        self._last = (t, ql, qr)

    def command(self, target, max_force):
        q = max(0.0, min(self.r.rcfg["claw"]["finger_travel"], target / 2.0))
        if abs(q - self.q_cmd) > 1e-6:
            self._t_cmd = self.r.s.t
        self.q_cmd = q
        for side in ("left", "right"):
            self.r._pub_joint(f"finger_{side}_joint", self.q_cmd)

    def _q(self):
        js = self.r.joints
        return js.get("finger_left_joint", self.q_cmd), js.get("finger_right_joint", self.q_cmd)

    def opening(self):
        return sum(self._q())

    def force(self):
        """Squeeze estimate = controller effort, ONLY while the fingers are stalled. While they move, the effort drives
        them (Gazebo claw run 13:41 reported 5.0 N with nothing between the fingers)."""
        if self.speed > self.MOVING_MPS or self.r.s.t - self._t_cmd < self.STARTUP_S:
            return 0.0
        ql, qr = self._q()
        return min(self.fmax, FINGER_P_GAIN * max(0.0, min(ql, qr) - self.q_cmd))

    def object_seen(self):
        if self.r.vision is not None:                 # flag belly_camera: the camera, not the ground truth
            return self.r.vision.seen(self.r.s.t, (float(self.r.p[0]), float(self.r.p[1])))
        o = self.r.box
        if o is None:
            return False
        return math.hypot(o[0] - self.r.p[0], o[1] - self.r.p[1]) < 0.03


def _body_R(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


# finger pad contacts (pad_contacts:=true, INC-2026-11-29-09 / -10), per pad l / r:
#   state = no_sensor (not subscribed) | no_messages (subscribed, nothing ever received) | contact | no_contact (messages
#           came, none newer than PAD_STALE_S: gz publishes only while touching); msgs = messages received so far;
#   n = contact points, fn = normal force on the pad (|body y|, N: the squeeze the box really gets), fz = force on the
#   pad along body z (N; < 0: the box hangs on it), zc = contact centroid height in the body frame (m), xs / zs = spread
#   of the points in body x / z (m: a patch or a point contact); numbers are "" when unknown (no_sensor / no_messages).
# pad_age = sim time since the older pad message (s)
PAD_COLS = ([f"pad_{k}_{s}" for s in ("l", "r") for k in ("state", "msgs", "n", "fn", "fz", "zc", "xs", "zs")]
            + ["pad_age"])
PAD_STALE_S = 0.05                    # the sensor runs at 100 Hz and gz publishes only while touching: older = no contact


def pad_points_from_msg(msg, side):
    """ros_gz_interfaces/msg/Contacts -> [(world xyz, force ON THE PAD xyz or None, depth)] for finger_<side>.
    gz convention (pad diagnostic 2026-11-29, results/pad_contact_diag/20261129_170847): body_1_wrench is the force
    collision1 exerts ON collision2 (pad = collision1: -4.44 N toward the box, +0.39 N up per pad = the box weight), so
    the force on the pad is body_2_wrench when the pad is collision1 and body_1_wrench when it is collision2."""
    key, out = f"finger_{side}", []
    for c in msg.contacts:
        if key in c.collision1.name:
            first = True
        elif key in c.collision2.name:
            first = False
        else:
            continue
        for k, p in enumerate(c.positions):
            f = None
            if k < len(c.wrenches):
                w = c.wrenches[k].body_2_wrench if first else c.wrenches[k].body_1_wrench
                f = (w.force.x, w.force.y, w.force.z)
            out.append(((p.x, p.y, p.z), f, c.depths[k] if k < len(c.depths) else 0.0))
    return out


def pad_contact_summary(S) -> dict:
    """Trace columns from S.pads = {"left" | "right": (stamp, [(xyz, force or None, depth)])} (None = not subscribed)
    and S.pad_msgs = {"left" | "right": messages received}, in the body frame of the pose at the message stamp.
    "No sensor" and "no messages" are written as states, never as a blank or a made-up 0 (INC-2026-11-29-10: a pad topic
    with no publisher left every cell blank, the same as a run without the sensor)."""
    out = {k: "" for k in PAD_COLS}
    pads = getattr(S, "pads", None)
    if pads is None:
        out["pad_state_l"] = out["pad_state_r"] = "no_sensor"
        return out
    counts = getattr(S, "pad_msgs", None) or {}
    buf, ages = getattr(S, "poses", None), []
    for side, s in (("left", "l"), ("right", "r")):
        rec = pads.get(side)
        out[f"pad_msgs_{s}"] = int(counts.get(side, 0 if rec is None else 1))
        if rec is None:
            out[f"pad_state_{s}"] = "no_messages"
            continue
        t, pts = rec
        ages.append(S.t - t)
        if S.t - t > PAD_STALE_S:
            pts = []
        out[f"pad_state_{s}"] = "contact" if pts else "no_contact"
        out[f"pad_n_{s}"] = len(pts)
        if not pts:
            out[f"pad_fn_{s}"], out[f"pad_fz_{s}"] = 0.0, 0.0           # messages came; none current: no contact
            continue
        pose = buf.at(t) if hasattr(buf, "at") else None
        if pose is None:
            continue
        R = _body_R(pose[1])
        P = np.array([R.T @ (np.asarray(x, float) - pose[0]) for x, _, _ in pts])
        out[f"pad_zc_{s}"] = float(P[:, 2].mean())
        out[f"pad_xs_{s}"], out[f"pad_zs_{s}"] = float(np.ptp(P[:, 0])), float(np.ptp(P[:, 2]))
        F = [R.T @ np.asarray(f, float) for _, f, _ in pts if f is not None]
        if F:
            Fs = np.sum(F, axis=0)
            out[f"pad_fn_{s}"], out[f"pad_fz_{s}"] = float(abs(Fs[1])), float(Fs[2])
    out["pad_age"] = max(ages) if ages else ""
    return out


def box_in_body(S) -> dict:
    """Box attitude + its offset from base_link in the body frame, using the body pose at the box odometry stamp."""
    out = {k: "" for k in ("box_roll", "box_pitch", "box_yaw", "box_age", "box_bx", "box_by", "box_bz")}
    b, rpy, tb = getattr(S, "box", None), getattr(S, "box_rpy", None), getattr(S, "box_t", None)
    if b is None or rpy is None or tb is None:
        return out
    out["box_roll"], out["box_pitch"], out["box_yaw"] = rpy
    out["box_age"] = S.t - tb
    buf = getattr(S, "poses", None)
    pose = buf.at(tb) if hasattr(buf, "at") else None
    if pose is None:
        return out
    o = _body_R(pose[1]).T @ (np.asarray(b, float) - pose[0])
    out["box_bx"], out["box_by"], out["box_bz"] = (float(v) for v in o)
    return out


class CoupledGzClawPlant(GzClawPlant):
    """Flag claw_coupled: the fingers are driven by gurdy4_control/CoupledGripperController (one squeeze effort per
    finger u on /claw_controller/commands, + = open; the controller adds the coupling on the finger difference).
    The claw logic's (target opening, max force) maps to: target ~ max opening -> u = +force (open and hold open);
    target ~ 0 -> u = -force (close / squeeze); anything else (hold where it is) -> u = 0.
    Squeeze estimate = the commanded |u| while closing and not travelling (the controller applies exactly that)."""

    def __init__(self, robot):
        super().__init__(robot)
        self.u = 0.0

    def command(self, target, max_force):
        f = min(float(max_force), self.fmax)
        full = self.r.rcfg["claw"]["max_opening"]
        u = f if target >= full - 0.002 else (-f if target <= 0.002 else 0.0)
        if u != self.u:
            self._t_cmd = self.r.s.t
        self.u = u
        self.r.s.send_claw_effort(u)

    def force(self):
        if self.u >= 0.0 or self.speed > self.MOVING_MPS or self.r.s.t - self._t_cmd < self.STARTUP_S:
            return 0.0
        return -self.u


def carried_object_xy(body_xy, obj_xy, new_body_xy):
    """Where a held object goes when the body is teleported: the same offset to the body (INC-2026-12-05-04)."""
    return (round(new_body_xy[0] + obj_xy[0] - body_xy[0], 6), round(new_body_xy[1] + obj_xy[1] - body_xy[1], 6))


class RosRobot:
    teleport_walk = True

    def __init__(self, sess, cfg, flags, rcfg, world, start_xy, obj=None):
        self.s, self.cfg, self.flags, self.rcfg, self.world = sess, cfg, flags, rcfg, world
        self.heights = standing_heights(rcfg)
        self.armed = self.ctrl = False
        self.cmd = np.zeros(3)
        self.vi = np.zeros(3)
        self.ki_v = 1.5
        self.walk_cmd = (0.0, 0.0)
        self.leg_pose, self.legs_moving, self.leg_target_t = "land" if sess.rigid else "stand", False, 0.0
        self.battery = 100.0
        self.obj = obj
        self.vision = None
        if flags.get("belly_camera") and obj is not None:   # box pose from the belly camera (ground truth: grading only)
            from gurdy4_walk.box_vision import BoxDetector, VisionTracker
            self.vision = VisionTracker(BoxDetector(rcfg, cfg.get("vision"),
                                                    (obj["width_m"], obj["width_m"], obj["height_m"])))
            sess.enable_down_camera()
            self._img_t = None
        import os as _os
        web_cam = flags.get("web_gazebo") and _os.environ.get("GURDY4_WEB_CAMERA") == "1"   # web UI camera panel
        if (flags.get("vlm_landing_check") or flags.get("vla_grasp") or web_cam) and self.vision is None:   # images only (VLA demos:
            sess.enable_down_camera()                 # the camera is recorded, the teacher still uses the box pose)
        self.plant = ((CoupledGzClawPlant if flags.get("claw_coupled") else GzClawPlant)(self)) if obj else None
        self.claw = Claw(self.plant, cfg, rcfg, flags) if obj else None
        self.diag: dict = {}
        self.seq = None
        self._grasp_xy = None         # claw (body) xy when the claw reported secured
        self.gait = None
        if flags.get("gentle_crawl") and not sess.rigid:      # scripted gentle25 crawl instead of teleported walking
            from gurdy4_walk.crawl_gait import CrawlGait
            self.gait = CrawlGait()
            self.teleport_walk = False
        self.teleport_to(*start_xy)

    def _height(self):
        """Standing base height for the pose the legs are REALLY in: always land with rigid_legs (the manager may
        command 'stand' after a landing; with rigid legs that pose never happens. First Gazebo run: the contact
        estimate used the stand height, the robot never counted as standing, takeoff timed out)."""
        pose = "land" if self.s.rigid else self.leg_pose
        return self.heights.get(pose, self.heights["land"])

    # ---------------------------------------------------------------- live data (from the session)
    @property
    def p(self):
        return self.s.p

    @property
    def joints(self):
        return self.s.joints

    @property
    def box(self):
        return self.s.box

    def yaw(self):
        return float(self.s.rpy[2])

    @property
    def tcp_body_xy(self):
        return tuple(self._kin().model.point("claw_tcp")[:2])

    def shift_body(self, dx, dy, dyaw=0.0, dz=0.0):
        """Flag claw_recentre: move the body (dx, dy) in the body frame, rotate it by dyaw and lower it by dz (flag
        claw_palm_stop) with every foot planted (IK on the MEASURED joints); the leg check then waits for these targets."""
        from gurdy4_modes.state import Code, Result
        from gurdy4_walk.recentre import shift_targets
        q = self._q_meas()
        if q is None or self.s.rigid:
            return Result(False, Code.WRONG_MODE, "no joint states (rigid legs)")
        tg, fault = shift_targets(self._kin(), q, (dx, dy), dyaw=dyaw, dz=dz)
        if fault:
            return Result(False, Code.WRONG_MODE, fault)
        self._custom_targets = tg
        for i, ql in enumerate(tg):
            for j, v in zip(LEG_JOINTS, ql):
                self._pub_joint(f"{j}_{i}", v)
        self.legs_moving, self.leg_target_t = True, self.s.t + 0.4
        return Result(True)

    def object_yaw(self):
        """The box yaw the robot believes (rad; square box: mod 90 deg): the camera's estimate (flag belly_camera), else
        the Gazebo box pose (the same stand-in as object_xy). None if unknown."""
        if self.vision is not None:
            e = getattr(self.vision, "last_reliable", None)
            return None if e is None or e.yaw_mod90 is None else float(e.yaw_mod90)
        rpy = getattr(self.s, "box_rpy", None)
        return None if rpy is None else float(rpy[2])

    def object_xy(self):
        """What the robot believes: the belly camera's estimate (flag belly_camera), else the Gazebo box pose."""
        if self.vision is not None:
            return self.vision.object_xy()
        return self.gt_object_xy()

    def gt_object_xy(self):
        """Gazebo ground truth (grading only when the camera is on)."""
        return None if self.s.box is None else (self.s.box[0], self.s.box[1])

    # ---------------------------------------------------------------- interface
    def _kin(self):
        if getattr(self, "_legkin", None) is None:
            from gurdy4_core.leg_load import LegKin
            from gurdy4_core.urdf_model import URDFModel
            self._legkin = LegKin(URDFModel.from_xacro(), self.rcfg["legs"]["count"])
        return self._legkin

    def trace_extra(self):
        """Gazebo-only columns for trace.csv: base pose, per-foot heights, all joints, box pose, finger speed."""
        S = self.s
        # sim_t = the simulator clock; the trace's t is the mission loop's clock (n x the nominal 0.05 s tick). They drift
        # apart if wait() overshoots in a slowed / bursty sim (GUI viewing run 2026-11-29, INC-2026-11-30-01): logged so
        # the drift can be measured, nothing uses it
        d = {"sim_t": float(S.t), "base_z": S.p[2], "yaw": S.rpy[2]}
        for i, h in enumerate(self.feet_heights()):
            d[f"foot{i}_h"] = h
        for i in range(self.rcfg["legs"]["count"]):
            for j in LEG_JOINTS:
                d[f"{j}_{i}"] = S.joints.get(f"{j}_{i}", "")
        d["finger_l"] = S.joints.get("finger_left_joint", "")
        d["finger_r"] = S.joints.get("finger_right_joint", "")
        d["finger_speed"] = self.plant.speed if self.plant else ""
        b = S.box
        d["box_x"], d["box_y"], d["box_z"] = (b if b else ("", "", ""))
        # the box in the claw (box slide investigation, failures of held-out v2 on the balanced robot): its attitude, its
        # odometry stamp, and its offset in the BODY frame with the body pose AT THAT STAMP (/box/odom is 20 Hz: pairing
        # it with the newest body pose read up to 22 mm of false offset in a 0.45 m/s leg shift); the measured finger
        # the commanded squeeze per finger (claw_coupled, N, + = open) and the pad contact sensors (the squeeze the box
        # really gets; the joint-effort columns read 0 in every sample of 2026-11-29: INC-2026-11-29-09)
        d.update(box_in_body(S))
        d["claw_u"] = self.plant.u if isinstance(self.plant, CoupledGzClawPlant) else ""
        d.update(pad_contact_summary(S))
        d["seq_phase"] = self.seq.label if self.seq is not None else ""
        # the flight layer, per sample (the landing slide of run 20261129_095337 could not be explained without it):
        # the manager's world velocity command, this node's velocity integrator, the twist sent to the plugin (yaw
        # frame) + enable, and the measured world velocity (odometry differences)
        d["cmd_vx"], d["cmd_vy"], d["cmd_vz"] = (float(v) for v in self.cmd)
        d["vi_x"], d["vi_y"], d["vi_z"] = (float(v) for v in self.vi)
        d["vi_drive"], d["vi_sat"] = float(getattr(self, "vi_drive", 0.0)), int(getattr(self, "vi_sat", False))
        tw = getattr(self, "_tw", (0.0, 0.0, 0.0, 0))
        d["tw_x"], d["tw_y"], d["tw_z"], d["tw_on"] = tw
        d["v_x"], d["v_y"] = float(S.v[0]), float(S.v[1])
        if self.vision is not None:                   # camera timing + the estimate, per sample (INC-2026-11-29-04)
            v = self.vision
            d["img_lag"] = v.lags[-1] if v.lags else ""
            b = v.last_reliable
            d["cam_x"], d["cam_y"] = (b.xy_world if b is not None else ("", ""))
        return d

    def feet_heights(self):
        """Each foot's height above the floor (m): FK of the MEASURED joints (rigid: the land pose) + body attitude.
        Was: base z minus the standing height of the TARGET pose; during a ground pose change that reported the
        standing robot 2-5 cm 'airborne' (Gazebo claw run 13:41: motors_off_in_air 103, replayed offline: 102)."""
        key = (self.s.t, float(self.s.p[2]), tuple(self.s.rpy), tuple(sorted(self.s.joints.items())), self.leg_pose)
        if getattr(self, "_fh_key", None) == key:          # FK is ~5 ms; state() is called several times per tick
            return self._fh
        self._fh_key = key
        self._fh = self._feet_heights()
        return self._fh

    def _wind_hold(self, st, S, dt):
        """Flag wind_hold (same law as NumpyRobot._wind_hold): wind feed-forward from attitude + the velocity
        integrator, clipped at the plugin's authority and frozen while its acceleration is saturated; the estimate is
        held while a foot touches. NOT RUN in Gazebo."""
        from gurdy4_flight.control import WindObserver, load_gains
        if getattr(self, "_vg", None) is None:
            self._vg = load_gains()[0]
        from gurdy4_modes.state import total_mass
        mass = total_mass(self.rcfg) + st.payload_kg
        if getattr(self, "_wo", None) is None:
            self._wo = WindObserver(mass, self._vg.velocity, self._vg.max_lin_acc)
        r, p_, y = S.rpy
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p_), math.sin(p_), math.cos(y), math.sin(y)
        R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                      [-sp, cp * sr, cp * cr]])
        if st.feet_contact > 0:
            ff = np.clip(-self._wo.d / self._wo.kv, -self._wo.lim, self._wo.lim)
        else:
            ff = self._wo.update(S.v, R, dt, mass=mass)
        lim = np.array([*self._wo.lim, 0.5])
        ff3 = np.array([ff[0], ff[1], 0.0])
        a_cmd = np.array(self._vg.velocity) * (self.cmd + self.vi + ff3 - S.v) / mass
        free = np.abs(a_cmd) < np.array(self._vg.max_lin_acc)
        if st.feet_contact == 0:
            self.vi = np.clip(self.vi + self.ki_v * (self.cmd - S.v) * dt * free, -lim, lim)
        return self.cmd + self.vi + ff3

    def _vi_step(self, st, S, dt):
        from gurdy4_flight.control import load_gains, vel_integrator_step
        from gurdy4_modes.state import total_mass
        if getattr(self, "_vg", None) is None:
            self._vg = load_gains()[0]
        sp = self.rcfg["speeds"]
        return vel_integrator_step(self.vi, self.cmd, S.v, dt, S.rpy[2], self._vg.velocity,
                                   total_mass(self.rcfg) + st.payload_kg, self._vg.max_lin_acc,
                                   (sp["fly_mps"], sp["fly_mps"], sp["climb_mps"]), ki=self.ki_v,
                                   desaturate=bool(self.flags.get("vi_desaturate")))

    def flight_settled(self, drive_max: float) -> bool:
        """The velocity integrator is at rest: |ki (cmd - v)| <= drive_max horizontally and nothing is clipped."""
        return getattr(self, "vi_drive", 0.0) <= drive_max and not getattr(self, "vi_sat", False)

    def _feet_heights(self):
        n = self.rcfg["legs"]["count"]
        q = None if self.s.rigid else self._q_meas()
        if q is None:
            q = [list(self.rcfg["legs"]["poses"]["land" if self.s.rigid else self.leg_pose])] * n
        r, pi, _ = self.s.rpy
        cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(pi), math.sin(pi)
        Rz = np.array([-sp, sr * cp, cr * cp])                         # world-z row of R(roll, pitch)
        fr = self.rcfg["legs"]["foot_radius"]
        return [float(self.s.p[2] + Rz @ self._kin().foot(i, q[i]) - fr) for i in range(n)]

    def landing_frame(self):
        """Flag vlm_landing_check: the newest belly-camera frame with the body pose AT its capture stamp (pose buffer,
        INC-2026-11-29-04), or None (no frame yet / no pose at that time)."""
        im = self.s.image
        if im is None:
            return None
        t_cap, rgb, _arr = im
        pose = self.s.poses.at(t_cap)
        if pose is None:
            return None
        opening = getattr(self.plant, "o", 0.09) if self.plant is not None else 0.09
        return {"t": t_cap, "now": self.s.t, "rgb": rgb, "xyz": pose[0], "rpy": pose[1], "opening": opening}

    def state(self) -> RobotState:
        S = self.s
        r, pi, _ = S.rpy
        fh = self.feet_heights()
        feet_h = min(fh)
        n_contact = sum(h < 0.01 for h in fh)
        on_ground = n_contact > 0
        holding = self.claw is not None and self.claw.state in ("holding", "lost")
        held = None
        if self.claw is not None and self.claw.state == "holding" and self.claw.secured and self._grasp_xy is not None:
            o = self.obj
            # anchored at the claw position when the grip was secured (claw at the body centre, TCP offset 2.7 mm):
            # the world entry of a picked object stays where it was grasped, while the body keeps moving during the
            # leg re-placement (offline 5.7 cm)
            held = (self._grasp_xy[0], self._grasp_xy[1], o.get("width_m", 0.05) / 2 * 1.42, o.get("height_m", 0.04))
        return RobotState(
            t=S.t, x=S.p[0], y=S.p[1], z=0.0 if on_ground else max(0.0, feet_h), vx=S.v[0], vy=S.v[1], vz=S.v[2],
            roll=r, pitch=pi, feet_contact=n_contact, battery_pct=self.battery,
            payload_kg=self.obj["mass_kg"] if holding else 0.0, grip_confirmed=bool(self.claw and self.claw.secured),
            armed=self.armed, leg_pose=self.leg_pose, legs_moving=self.legs_moving, holding=holding, held=held)

    def arm(self):
        self.armed = True

    def disarm(self):
        self.armed = self.ctrl = False
        self._wo = None                                  # flag wind_hold: a new wind estimate for the next flight
        self.cmd[:] = 0
        self.s.send_twist(0, 0, 0, False)

    def enable_flight_controller(self, on):
        self.ctrl = bool(on and self.armed)
        self.vi[:] = 0

    def set_velocity(self, vx, vy, vz):
        self.cmd = np.array([vx, vy, vz], float)

    def walk(self, vx, vy):
        self.walk_cmd = (vx, vy)

    def teleport_to(self, x, y):
        z = self._height() + 0.01
        S = self.s
        box = getattr(S, "box", None)
        carry = (self.claw is not None and self.claw.state == "holding" and self.claw.secured and box is not None
                 and self.obj is not None)
        if carry:                                      # INC-2026-12-05-04: a teleported walk carries a SECURED object along
            bx, by = carried_object_xy((float(S.p[0]), float(S.p[1])), (box[0], box[1]), (x, y))
            bz = box[2] - float(S.p[2]) + z
        S.set_pose("gurdy4", x, y, z)
        if carry:
            S.set_pose(self.obj["name"], bx, by, bz)

    def _q_meas(self):
        n = self.rcfg["legs"]["count"]
        J = self.s.joints
        if not all(f"{j}_{i}" in J for i in range(n) for j in LEG_JOINTS):
            return None
        return [[J[f"{j}_{i}"] for j in LEG_JOINTS] for i in range(n)]

    def set_leg_pose(self, name):
        self._custom_targets = None
        if self.seq is not None and name == self.leg_pose and not self.seq.fault:
            return          # already sequencing to this pose: a restart would re-plan from a mid-phase state (run 04:12)
        self.leg_pose, self.legs_moving = name, True
        self.leg_target_t = self.s.t + 0.6
        if not self.s.rigid and self.flags.get("leg_step_sequence"):
            n = self.rcfg["legs"]["count"]
            q0 = self._q_meas() or [list(self.rcfg["legs"]["poses"]["stand"]) for _ in range(n)]
            if getattr(self, "_legkin", None) is None:
                from gurdy4_core.leg_load import LegKin
                from gurdy4_core.urdf_model import URDFModel
                self._legkin = LegKin(URDFModel.from_xacro(), n)
            self.seq = LegSequence(q0, [list(self.rcfg["legs"]["poses"][name]) for _ in range(n)],
                                   self.rcfg["legs"]["angles_deg"], self.cfg.get("leg_sequence"), kin=self._legkin)
            return
        if not self.s.rigid:
            for i in range(self.rcfg["legs"]["count"]):
                for j, q in zip(LEG_JOINTS, self.rcfg["legs"]["poses"][name]):
                    self._pub_joint(f"{j}_{i}", q)

    def _pub_joint(self, name, q):
        self.s.send_joint(name, q)

    def reset_to(self, start_xy, world):
        self.disarm()
        self.world = world
        self.teleport_to(*start_xy)
        self.battery = 100.0
        self.s.wait(1.0)
        return self

    # ---------------------------------------------------------------- loop
    def step(self, dt):
        S = self.s
        t_before = S.t
        S.wait(dt)
        if self.flags.get("sim_dt") and S.t > t_before:
            dt = S.t - t_before                       # flag sim_dt: the measured sim interval (wait() can overshoot)
        self.last_dt = dt                             # what the mission loop passes on to the manager / mission / recorder
        if self.seq is not None:
            tg = self.seq.update(dt, self._q_meas())
            for i, q in enumerate(tg):
                for j, v in zip(LEG_JOINTS, q):
                    self._pub_joint(f"{j}_{i}", v)
            self.diag["leg_sequence"] = {"phase": self.seq.label, "log": self.seq.log[-6:], "fault": self.seq.fault}
            if self.seq.done:
                self.seq, self.legs_moving = None, False
            return self._step_rest(dt)
        if self.gait is not None and not self.legs_moving and (any(self.walk_cmd) or self.gait.active):
            vx, vy = self.walk_cmd                        # world frame (missions) -> body frame for the crawl
            yaw = S.rpy[2]
            c, s_ = math.cos(yaw), math.sin(yaw)
            tg = self.gait.targets(dt, (c * vx + s_ * vy, -s_ * vx + c * vy, 0.0))
            for i, q in enumerate(tg):
                for j, v in zip(LEG_JOINTS, q):
                    self._pub_joint(f"{j}_{i}", v)
            self.diag["gait"] = {"preset": self.gait.preset, "t": round(self.gait.t, 2), "active": self.gait.active}
            return self._step_rest(dt)
        if self.legs_moving:
            if self.s.rigid:
                self.legs_moving = S.t < self.leg_target_t
            else:
                n_legs = self.rcfg["legs"]["count"]
                names = [f"{j}_{i}" for i in range(n_legs) for j in LEG_JOINTS]
                ct = getattr(self, "_custom_targets", None)
                flat = [v for ql in ct for v in ql] if ct else self.rcfg["legs"]["poses"][self.leg_pose] * n_legs
                errs = [abs(S.joints.get(n, 1e9) - q) for n, q in zip(names, flat)]
                self.legs_moving = max(errs) > 0.05 or S.t < self.leg_target_t
                k = max(range(len(errs)), key=lambda i: errs[i])
                self.diag["leg_err"] = {"pose": self.leg_pose, "worst_joint": names[k], "err_rad": round(errs[k], 4),
                                        "joints": {n: round(S.joints.get(n, float("nan")), 4) for n in names}}
        self._step_rest(dt)

    def _step_rest(self, dt):
        S = self.s
        if self.vision is not None and S.image is not None and S.image[0] != self._img_t:
            t_cap = self._img_t = S.image[0]
            pose = S.poses.at(t_cap)
            if pose is None:                          # no odometry at the capture time: never guess with a newer pose
                self.vision.n_skipped += 1
            else:
                self.vision.lags.append(S.t - t_cap)  # processing time - capture time (measured)
                self.vision.update(S.image[1], pose[0], pose[1], self.tcp_body_xy, t_cap)
        if self.claw is not None:
            self.plant.sample()
            self.claw.update(dt)
            if self.claw.state == "holding" and self.claw.secured:
                if self._grasp_xy is None:
                    self._grasp_xy = (float(S.p[0]), float(S.p[1]))
            else:
                self._grasp_xy = None
        st = self.state()
        if self.ctrl and self.armed:
            if self.flags.get("wind_hold"):
                vw = self._wind_hold(st, S, dt)
            else:
                if st.feet_contact == 0:                  # anti-windup (INC-2026-11-29-06): no integration while clipped
                    self.vi, self.vi_drive, self.vi_sat = self._vi_step(st, S, dt)
                else:
                    self.vi_drive, self.vi_sat = 0.0, False
                vw = self.cmd + self.vi
            yaw = S.rpy[2]
            c, s_ = math.cos(yaw), math.sin(yaw)
            self._tw = (c * vw[0] + s_ * vw[1], -s_ * vw[0] + c * vw[1], float(vw[2]), 1)
            S.send_twist(*self._tw[:3], True)
            p = hover_power_w(self.rcfg, st.payload_kg)
        else:
            self._tw = (0.0, 0.0, 0.0, 0)
            S.send_twist(0, 0, 0, False)
            p = walk_power_w(self.rcfg) if any(self.walk_cmd) else stand_power_w(self.rcfg)
        self.battery = max(0.0, self.battery - pct_of_battery(self.rcfg, p * dt))


class RosSession:
    """rclpy node + topics; `with RosSession() as s: run(s.backend)`."""

    def __init__(self, world="empty", rigid=None):
        self.world_name = world
        self.rigid = rigid
        self.p, self.v, self.rpy, self.t = np.zeros(3), np.zeros(3), (0.0, 0.0, 0.0), 0.0
        self.joints: dict = {}
        self.box = None
        self.pads = None              # finger pad contacts {"left" | "right": (stamp, points)}; None = not subscribed
        self.pad_msgs = {"left": 0, "right": 0}
        self.image = None             # (capture time, RGB uint8 H x W x 3, arrival time) from /gurdy4/down_camera
        self._last = None
        from gurdy4_flight.pose_buffer import PoseBuffer
        self.poses = PoseBuffer()     # odometry history: a frame is projected with the pose at its capture time

    def __enter__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, Float64
        self._rclpy, self._Twist, self._Bool, self._F64 = rclpy, Twist, Bool, Float64
        rclpy.init()
        self.node = Node("gurdy4_mission_test", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.pub_v = self.node.create_publisher(Twist, "/gurdy4/cmd_vel_air", 10)
        self.pub_e = self.node.create_publisher(Bool, "/gurdy4/flight_enable", 10)
        self.pub_j: dict = {}
        self.node.create_subscription(Odometry, "/gurdy4/odom", self._odom, 20)
        self.node.create_subscription(JointState, "/gurdy4/joint_states", self._js, 20)
        self.node.create_subscription(Odometry, "/box/odom", self._box, 10)
        try:                                          # finger pad contacts (pad_contacts:=true; logging only)
            from ros_gz_interfaces.msg import Contacts
            self.pads = {}                            # subscribed: "no_messages" until the first one arrives
            for side in ("left", "right"):
                self.node.create_subscription(Contacts, f"/gurdy4/pad_{side}/contacts",
                                              lambda m, sd=side: self._pad(sd, m), 20)
        except ImportError:
            print("ros_gz_interfaces not found: no pad contact columns", flush=True)
        t0 = time.monotonic()
        while self._last is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() - t0 > 60:
                raise RuntimeError("no /gurdy4/odom for 60 s (spawn / bridge problem)")
        if self.rigid is None:
            self.wait(1.0)
            self.rigid = not self.joints              # no joint states -> rigid_legs build
        elif not self.rigid:
            # joint-controlled legs: the joint states MUST arrive (guessing "rigid" from a late topic made the first
            # leg-sequence claw run fly in the stand pose: crouch never commanded, claw missed the box)
            t0 = time.monotonic()
            while not self.joints:
                self._rclpy.spin_once(self.node, timeout_sec=0.1)
                if time.monotonic() - t0 > 30:
                    raise RuntimeError("no /gurdy4/joint_states for 30 s (joint_ctrl bridge?)")
        return self

    def __exit__(self, *exc):
        for _ in range(5):
            self.send_twist(0, 0, 0, False)
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_node()
        self._rclpy.shutdown()
        return False

    def backend(self, cfg, flags, rcfg, world, start_xy, obj=None):
        return RosRobot(self, cfg, flags, rcfg, world, start_xy, obj)

    # ---------------------------------------------------------------- callbacks
    def _odom(self, msg):
        from gurdy4_flight.first_flight import quat_to_rpy
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        pn = np.array([p.x, p.y, p.z])
        if self._last is not None and t > self._last[0]:
            a = min(1.0, (t - self._last[0]) / 0.05)
            self.v = self.v + a * ((pn - self._last[1]) / (t - self._last[0]) - self.v)
        self._last = (t, pn)
        self.p, self.t, self.rpy = pn, t, quat_to_rpy(q.x, q.y, q.z, q.w)
        self.poses.add(t, pn, self.rpy)

    def _js(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def enable_down_camera(self):
        from sensor_msgs.msg import Image
        self.node.create_subscription(Image, "/gurdy4/down_camera", self._img, 2)

    def _img(self, msg):
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        # capture time = the image header stamp (sim time of the render), NOT the arrival: the frame used to be stamped
        # and projected at arrival, ~40-100 ms later while the body still moved (INC-2026-11-29-04)
        st = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.image = (st if st > 0.0 else self.t, a[..., ::-1] if msg.encoding == "bgr8" else a, self.t)

    def _pad(self, side, msg):
        self.pad_msgs[side] += 1
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.pads[side] = (t if t > 0.0 else self.t, pad_points_from_msg(msg, side))

    def _box(self, msg):
        from gurdy4_flight.first_flight import quat_to_rpy
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.box = (p.x, p.y, p.z)
        self.box_rpy = quat_to_rpy(q.x, q.y, q.z, q.w)
        self.box_t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

    # ---------------------------------------------------------------- actions
    def wait(self, dt):
        """Spin until sim time advanced dt (wall limit 5 s: a stalled sim is an error, not a hang)."""
        target, t0 = self.t + dt, time.monotonic()
        while self.t < target:
            self._rclpy.spin_once(self.node, timeout_sec=0.02)
            if time.monotonic() - t0 > 5.0 + dt:
                raise RuntimeError("simulation time stopped advancing")

    def send_twist(self, vx, vy, vz, enable):
        tw = self._Twist()
        tw.linear.x, tw.linear.y, tw.linear.z = float(vx), float(vy), float(vz)
        self.pub_v.publish(tw)
        self.pub_e.publish(self._Bool(data=bool(enable)))

    def send_claw_effort(self, u):
        """One squeeze effort (N per finger, + = open) to gurdy4_control/CoupledGripperController."""
        if getattr(self, "pub_claw", None) is None:
            from std_msgs.msg import Float64MultiArray
            self._F64MA = Float64MultiArray
            self.pub_claw = self.node.create_publisher(Float64MultiArray, "/claw_controller/commands", 10)
        self.pub_claw.publish(self._F64MA(data=[float(u)]))

    def send_joint(self, name, q):
        if name not in self.pub_j:
            self.pub_j[name] = self.node.create_publisher(self._F64, f"/gurdy4/joint/{name}/cmd", 10)
        self.pub_j[name].publish(self._F64(data=float(q)))

    def set_pose(self, model, x, y, z):
        req = f'name: "{model}" position {{x: {x} y: {y} z: {z}}} orientation {{w: 1}}'
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.world_name}/set_pose", "--reqtype", "gz.msgs.Pose",
                            "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                           capture_output=True, text=True, timeout=10)
        if "true" not in r.stdout:
            raise RuntimeError(f"set_pose failed: {r.stdout} {r.stderr}")
        self.wait(0.5)
