"""Belly-claw grasp VLA demos (flag vla_grasp, off): the SCRIPTED claw mission is the teacher; only its grasp window is
recorded (re-centre -> lower to the palm -> pre-close check -> close -> lift with the legs -> stable), rows at
RECORD_HZ in SIM time. Success = simulator ground truth only (offline: the model's object is held; Gazebo: held AND the
box rose >= 5 mm). The flight to the box and the land-over stay classical and are not recorded.
Offline (numpy robot, its rendered belly camera; the offline box is always square: yaw is NOT randomised offline) and
Gazebo (one session: per episode the robot is teleported to the start and the box set to the plan pose incl. its yaw;
after the window the claw releases and the legs stand; NOT RUN yet)."""
from __future__ import annotations

import copy
import math
import time

from gurdy4_core import vla_record as R
from gurdy4_modes.config import load_all
from gurdy4_modes.manager import ModeManager
from gurdy4_modes.missions import ClawCmd, Ctx, Legs, Mission, StepFailed, claw_mission, claw_offset

from .mission_runs import CLAW_FLAGS, Recorder, load_tests, make_world

GRASP_START = ("Recentre", "LowerToPalm", "PreCloseCheck")
TEACHER_FLAGS = {"leg_step_sequence": True, "claw_coupled": True, "claw_recentre": True}   # = scripts/claw_mission_test.sh


def _yaw_err(r):
    oy = r.object_yaw() if hasattr(r, "object_yaw") else None
    if oy is None:
        return 0.0
    d = (oy - r.yaw()) % (math.pi / 2)
    return d - math.pi / 2 if d > math.pi / 4 else d


def claw_opening(r) -> float:
    """The claw opening (m) from the numpy model's plant (.o) or the Gazebo plant (.opening()); NaN only without a claw
    (INC-2026-12-04-01: reading only .o gave NaN in every Gazebo row)."""
    p = getattr(r, "plant", None)
    if p is None:
        return float("nan")
    o = getattr(p, "opening", None)
    if callable(o):
        return float(o())
    return float(getattr(p, "o", float("nan")))


class GraspTap:
    """Wraps the mission Recorder: each tick also records one VLA row when the grasp window is open and a row is due."""

    def __init__(self, rec, r, mission, ctx, writer, hz=R.RECORD_HZ):
        self.rec, self.r, self.m, self.c, self.w, self.hz = rec, r, mission, ctx, writer, hz
        self.t, self.last = 0.0, None
        self.open, self.grip, self.n_shift = False, 0.0, 0
        self.shift = (0.0, 0.0, 0.0)

    def sample(self, dt):
        self.rec.sample(dt)
        self.t += dt
        m = self.m
        if not (0 <= m.i < len(m.steps)):
            return
        st = m.steps[m.i]
        name = type(st).__name__
        if not self.open:
            if name not in GRASP_START and not (name == "ClawCmd" and st.cmd == "close"):
                return
            self.open = True
        shifts = getattr(st, "shifts", None)
        if shifts is not None and len(shifts) > self.n_shift:
            self.n_shift = len(shifts)
            s = shifts[-1]
            self.shift = (s["dx"], s["dy"], s["dyaw"])
        if name == "ClawCmd" and st.cmd == "close":
            self.grip = 1.0
        lift = 1.0 if (name == "Legs" and self.grip and getattr(st, "pose", "") == "land") else 0.0
        if not R.row_due(self.t, self.last, self.hz):
            return
        self.last = self.t
        try:
            ex, ey = (float(v) for v in claw_offset(self.c))
        except StepFailed:
            ex = ey = float("nan")
        opening = claw_opening(self.r)
        fr = self.r.landing_frame() if hasattr(self.r, "landing_frame") else None
        self.w.add(self.t, [ex, ey, _yaw_err(self.r), opening], [*self.shift, self.grip, lift],
                   None if fr is None else fr["rgb"])
        self.shift = (0.0, 0.0, 0.0)                           # a shift is the command issued in THIS row's interval


HIP_HEADROOM_RAD = 0.33            # predicted |hip yaw| for the whole re-centre from the crouch (limit 0.60): Gazebo
                                   # needed ~0.27 rad more than the model in the dev check (seed 4: 0.34 model, 0.61 Gazebo)
_KIN = None


def teacher_feasible(plan) -> tuple:
    """Can the scripted re-centre do this plan? Kinematic replay (the re-centre's own IK, 4 deg steps) of the landing
    offset + the box yaw (mod 90) from the palm-stop crouch; feasible = every target inside the joint limits AND
    max |hip yaw| <= HIP_HEADROOM_RAD (INC-2026-12-03-13)."""
    global _KIN
    from gurdy4_core.leg_load import LegKin
    from gurdy4_core.robot import load_robot
    from gurdy4_core.urdf_model import URDFModel
    from gurdy4_walk.recentre import MAX_YAW_STEP, shift_targets
    if _KIN is None:
        rc = load_robot()
        _KIN = (LegKin(URDFModel.from_xacro(claw_palm_stop="true"), rc["legs"]["count"]),
                [list(rc["claw"]["palm_stop"]["crouch"]) for _ in range(rc["legs"]["count"])])
    kin, q0 = _KIN
    yaw = (plan["box_yaw"] + math.pi / 4) % (math.pi / 2) - math.pi / 4
    n = max(1, math.ceil(abs(yaw) / MAX_YAW_STEP - 1e-9))
    q, worst = [list(x) for x in q0], 0.0
    for k in range(n):
        q, fault = shift_targets(kin, q, (plan["land_dx"], plan["land_dy"]) if k == 0 else (0.0, 0.0), dyaw=yaw / n)
        if fault:
            return False, fault
        worst = max(worst, max(abs(leg[0]) for leg in q))
    return (worst <= HIP_HEADROOM_RAD), f"max |hip yaw| {worst:.3f} rad (headroom {HIP_HEADROOM_RAD})"


MIN_FREE_BYTES = 3_000_000_000     # stop new episodes below 3 GB free on Windows C: (WSL's virtual disk lives there)


def c_free_bytes() -> int:
    """Free bytes on Windows C:. VLA_DISK_FILE ('<bytes> <epoch>', written by the host queue every ~20 s: the Gazebo container
    cannot see /mnt/c) else /mnt/c directly. A missing or stale (> 120 s) reading counts as 0 (fail safe: stop)."""
    import os
    import shutil
    f = os.environ.get("VLA_DISK_FILE")
    if f:
        try:
            b, t = open(f).read().split()[:2]
            return int(b) if time.time() - float(t) <= 120 else 0
        except (OSError, ValueError):
            return 0
    try:
        return shutil.disk_usage(os.environ.get("VLA_DISK_PATH", "/mnt/c")).free
    except OSError:
        return 0


def set_box_pose(sess, x, y, z, yaw, model="box"):
    """Gazebo: the box at (x, y, z) with its yaw (the session's set_pose has no orientation)."""
    import subprocess
    req = (f'name: "{model}" position {{x: {x} y: {y} z: {z}}} '
           f'orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(["gz", "service", "-s", f"/world/{sess.world_name}/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True,
                       timeout=10)
    if "true" not in r.stdout:
        raise RuntimeError(f"box set_pose failed: {r.stdout} {r.stderr}")


def run_vla_demos(make_backend, T=None, seconds=None, extra_flags=None, out_dir=None):
    """mission_test.py --mission vla_demos: VLA_N episodes from VLA_SEED0 (env; offline dry run: 2) into OUT/episodes;
    pass = the smoke verdict when VLA_N >= 10, else every episode recorded with >= 10 rows and no error."""
    import os
    from pathlib import Path
    offline = make_backend.__name__ == "offline_backend"
    n = 2 if offline else int(os.environ.get("VLA_N", "10"))
    seed0 = int(os.environ.get("VLA_SEED0", "0"))
    root = Path(out_dir or ".") / ("episodes_offline" if offline else "episodes")
    deadline = float(os.environ.get("VLA_DEADLINE") or 0) or None      # epoch s: no episode starts unless it can end first
    est = float(os.environ.get("VLA_EP_EST_S", "120"))
    dirs, stopped, disk_stop = [], False, False
    seed, k, tries = seed0, 0, 0
    while k < n and tries < 3 * n:
        tries += 1
        if not teacher_feasible(R.episode_plan(seed))[0]:     # outside the teacher's envelope: not a demo (next seed)
            seed += 1
            continue
        if deadline is not None and time.time() + est > deadline:
            stopped = True
            break
        if c_free_bytes() < MIN_FREE_BYTES:            # keep what was recorded, start nothing new
            disk_stop = True
            break
        dirs.append(record_episode(make_backend, seed, root, k, extra_flags=extra_flags))
        seed, k = seed + 1, k + 1
    import json
    metas = [json.loads((d / "meta.json").read_text()) for d in dirs]
    v = R.smoke_verdict(root) if root.exists() else {"pass": False, "successes": 0}
    ok = bool(metas) and (v["pass"] if n >= 10 else all(m["frames"] >= 10 and m["outcome"] != "error" for m in metas))
    c = {"episodes": {"value": len(metas), "threshold": n, "ok": len(metas) == n, "unit": ""},
         "successes": {"value": v["successes"], "threshold": R.SMOKE_MIN_SUCCESS if n >= 10 else 0, "ok": ok, "unit": ""}}
    return {"test": "vla_demos", "pass": bool(ok), "diag": {"smoke": v, "outcomes": [m["outcome"] for m in metas],
                                                         "stopped_by_deadline": stopped, "stopped_by_disk": disk_stop,
                                                         "c_free_gb_end": round(c_free_bytes() / 1e9, 2)},
            "episodes": {"vla": {"status": "done", "reason": "", "checks": c, "modes": [], "log": []}}}


def grasp_success(r, box_z0=None) -> bool:
    obj = getattr(r, "obj", None)
    if obj is not None and hasattr(obj, "held"):
        return bool(obj.held)                                  # offline: the model's ground truth
    s = r.state()
    box = getattr(getattr(r, "s", None), "box", None)
    return bool(getattr(s, "holding", False) and box is not None and box_z0 is not None and box[2] >= box_z0 + 0.005)


def record_episode(make_backend, seed, out_root, index, T=None, extra_flags=None, seconds=150.0):
    """One demo: plan -> spawn the box -> the scripted claw mission up to the lift (no flight home) -> episode dir."""
    from .mission_runs import drive
    T = copy.deepcopy(T or load_tests())
    p = R.episode_plan(seed)
    C = T["claw_mission"]
    o = {**C["object"], "x": p["box_x"], "y": p["box_y"]}
    cfg, flags, rcfg = load_all(**{**CLAW_FLAGS, **TEACHER_FLAGS, **(extra_flags or {})})
    world = make_world(T, o)
    r = make_backend(cfg, flags, rcfg, world, tuple(C["start"]), obj=o)
    import os
    fresh = os.environ.get("VLA_FRESH_STACK") == "1"          # a new Gazebo stack per episode (INC-2026-12-03-14)
    box_z0 = None
    if hasattr(r, "teleport_to") and hasattr(getattr(r, "s", None), "set_pose"):     # Gazebo
        if not fresh:
            r.teleport_to(*C["start"])
        set_box_pose(r.s, p["box_x"], p["box_y"], o["height_m"] / 2 + 0.001, p["box_yaw"])
        box_z0 = o["height_m"] / 2
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else None
    ctx = Ctx(mm, claw=getattr(r, "claw", None))
    full = claw_mission(ctx, o["name"], (o["x"] + p["land_dx"], o["y"] + p["land_dy"]), tuple(C["home"]), C["alt_m"],
                        obj_height_m=o.get("height_m"))
    k = next(i for i, s in enumerate(full.steps) if type(s).__name__ == "ClawCmd" and s.cmd == "close")
    cut = next(i for i in range(k, len(full.steps)) if type(full.steps[i]).__name__ == "Takeoff")
    m = Mission(ctx, full.steps[:cut], full.flag)
    reset = Mission(ctx, [ClawCmd("release"), Legs("stand")], full.flag)
    w = R.EpisodeWriter(out_root, index, {**p, "object": o["name"], "backend": "offline" if hasattr(r, "offline") else "gazebo"})
    tap = GraspTap(Recorder(mm, r), r, m, ctx, w)
    t0 = time.monotonic()
    try:
        drive(r, mm, m, tap, seconds)
        ok = m.status == "done" and grasp_success(r, box_z0)
        w.close({"outcome": "success" if ok else "fail", "detail": f"{m.status}: {m.reason}"[:200],
                 "time_s": round(tap.t, 2)})
        if not hasattr(r, "offline") and not fresh:            # one-session mode only: let go and stand
            drive(r, mm, reset, Recorder(mm, r), 20.0)
    except Exception as e:                                     # noqa: BLE001  recorded as an error, the run goes on
        w.close({"outcome": "error", "detail": f"{type(e).__name__}: {e}"[:200], "time_s": round(time.monotonic() - t0, 2)})
    return w.dir
