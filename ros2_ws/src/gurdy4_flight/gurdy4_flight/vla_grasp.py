"""Grasp VLA controller + held-out eval episodes (flag vla_grasp, off; docs/vla_plan.md).

The VLA replaces ONLY the grasp phase after the classical land-over + crouch. Its action (5) = body shift dx, dy, dyaw,
grip_cmd, lift_cmd (gurdy4_core.vla_export.ACTION_NAMES). The controller applies it through the SAME safe primitives as
the scripted teacher:
  * a shift goes through robot.shift_body (IK with every foot planted, joint limits checked; clamped to MAX_SHIFT_M /
    MAX_YAW_STEP); refusals are failures, never forced;
  * grip_cmd >= 0.5 -> the palm-stop lower (the teacher's fixed LowerToPalm, not in the action space) then claw close;
  * lift_cmd >= 0.5 once secured -> legs "land" (the teacher's lift).
Flight, the land-over, every safety rule and the claw's own force / slip logic stay classical.

Episode scoring (simulator ground truth, the brief docs/vla_grasp_heldout_format.md): success = held, the box rose >= 5 mm,
still held 5 s after the lift; knocked_over = box tilt > 30 deg or moved > 3 cm before the close; dropped = held then not;
false_secured = the claw reported "secured" while the ground truth was not held."""
from __future__ import annotations

import base64
import json
import math
import time
import urllib.request

import numpy as np

from gurdy4_modes.missions import ClawCmd, Ctx, Legs, LowerToPalm, Mission, PreCloseCheck, Recentre, Step, StepFailed, \
    claw_mission, claw_offset
from gurdy4_modes.state import Result

HZ = 10.0
SHIFT_MIN_M, YAW_MIN_RAD = 0.0005, math.radians(0.2)
HOLD_AFTER_LIFT_S = 5.0


class VLAClient:
    """stdlib HTTP client for scripts/vla_server.py; records the latency of every /act."""

    def __init__(self, url, timeout_s=30.0):
        self.url, self.timeout_s, self.ms = url.rstrip("/"), timeout_s, []

    def _post(self, path, obj):
        req = urllib.request.Request(self.url + path, json.dumps(obj).encode(), {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
            return json.loads(r.read())

    def reset(self):
        self._post("/reset", {})

    def act(self, state, rgb, task="pick up the box under you"):
        img = np.ascontiguousarray(rgb, dtype=np.uint8)
        t0 = time.perf_counter()
        out = self._post("/act", {"task": task, "state": [float(v) for v in state],
                                  "belly": {"h": img.shape[0], "w": img.shape[1], "b64": base64.b64encode(img.tobytes()).decode()}})
        self.ms.append((time.perf_counter() - t0) * 1000.0)
        if "action" not in out:
            raise StepFailed(f"vla server: {out.get('error', out)}")
        return out["action"]


def _yaw_err(r):
    oy = r.object_yaw() if hasattr(r, "object_yaw") else None
    if oy is None:
        return 0.0
    d = (oy - r.yaw()) % (math.pi / 2)
    return d - math.pi / 2 if d > math.pi / 4 else d


class VLAGrasp(Step):
    name = "vla grasp (re-centre + close + lift)"

    def __init__(self, client, timeout_s=40.0):
        self.client, self.timeout_s = client, timeout_s

    def start(self, c):
        self.client.reset()
        self.t, self.last = 0.0, None
        self.phase = "align"            # align -> lower -> close -> lift -> done
        self.n_calls = self.n_shifts = 0
        self.close_xy = None
        return Result(True)

    def done(self, c):
        r, mm = c.mm.robot, c.mm
        st = r.state()
        if self.phase == "lower":
            if not st.legs_moving:
                if not c.claw.close():
                    raise StepFailed("claw close refused")
                self.phase = "close"
            return False
        if self.phase == "close":
            if c.claw.state == "empty":
                raise StepFailed("claw closed on nothing (object missed)")
            if c.claw.secured:
                self.phase = "secured"
            return False
        if self.phase == "lift":
            seq = getattr(r, "seq", None)
            if seq is not None and seq.fault:
                raise StepFailed(f"leg sequence fault: {seq.fault}")
            return st.leg_pose == "land" and not st.legs_moving
        if st.legs_moving:                                   # one command at a time, like the teacher
            return False
        now = getattr(c, "t", 0.0)
        if self.last is not None and now - self.last < 1.0 / HZ - 1e-6:
            return False
        self.last = now
        try:
            ex, ey = (float(v) for v in claw_offset(c))
        except StepFailed:
            ex = ey = 0.0
        fr = r.landing_frame() if hasattr(r, "landing_frame") else None
        if fr is None:
            return False
        a = self.client.act([ex, ey, _yaw_err(r)], fr["rgb"])
        self.n_calls += 1
        dx, dy, dyaw, grip, lift = (float(v) for v in a[:5])
        if self.phase == "secured":
            if lift >= 0.5:
                res = mm.set_leg_pose("land")
                if not res:
                    raise StepFailed(f"lift refused: {res.reason}")
                self.phase = "lift"
            return False
        if grip >= 0.5:
            self.close_xy = getattr(getattr(r, "s", None), "box", None)
            LowerToPalm().start(c) if mm.flags.get("claw_palm_stop") else None
            self.phase = "lower" if mm.flags.get("claw_palm_stop") else "close"
            if self.phase == "close" and not c.claw.close():
                raise StepFailed("claw close refused")
            return False
        from gurdy4_walk.recentre import MAX_SHIFT_M, MAX_YAW_STEP
        n = math.hypot(dx, dy)
        if n < SHIFT_MIN_M and abs(dyaw) < YAW_MIN_RAD:
            return False
        if n > 0.95 * MAX_SHIFT_M:
            dx, dy = dx * 0.95 * MAX_SHIFT_M / n, dy * 0.95 * MAX_SHIFT_M / n
        dyaw = max(-MAX_YAW_STEP, min(MAX_YAW_STEP, dyaw))
        res = r.shift_body(dx, dy, dyaw=dyaw)
        if not res:
            raise StepFailed(f"vla shift refused: {res.reason}")
        self.n_shifts += 1
        return False


def grasp_steps(controller, client=None):
    if controller == "scripted":
        return [Recentre(), LowerToPalm(), PreCloseCheck(), ClawCmd("close"), Legs("land")]
    if controller == "vla":
        return [VLAGrasp(client)]
    raise ValueError(controller)


def _box_gt(r):
    s = getattr(r, "s", None)
    b, rpy = getattr(s, "box", None), getattr(s, "box_rpy", None)
    if b is None:                                            # offline numpy model: no box attitude
        o = getattr(r, "obj", None)
        return None if o is None else (o.x, o.y, 0.0, 0.0, 0.0)
    return (b[0], b[1], b[2], *(rpy[:2] if rpy else (0.0, 0.0)))


def run_case(make_backend, case, controller, client=None, T=None, extra_flags=None, seconds=180.0):
    """One held-out (or dev) case with one controller. Returns the scored record (no file writing)."""
    from .mission_runs import CLAW_FLAGS, Recorder, drive, load_tests, make_world
    from .vla_demos import TEACHER_FLAGS, set_box_pose
    from gurdy4_modes.config import load_all
    from gurdy4_modes.manager import ModeManager
    import copy
    import os
    T = copy.deepcopy(T or load_tests())
    C = T["claw_mission"]
    bx, by = case["box_xy"]
    yaw = math.radians(case.get("box_yaw_deg", 0.0))
    o = {**C["object"], "x": bx, "y": by}
    cfg, flags, rcfg = load_all(**{**CLAW_FLAGS, **TEACHER_FLAGS, "vla_grasp": True, **(extra_flags or {})})
    world = make_world(T, o)
    r = make_backend(cfg, flags, rcfg, world, tuple(C["start"]), obj=o)
    gz = hasattr(r, "teleport_to") and hasattr(getattr(r, "s", None), "set_pose")
    if gz:
        set_box_pose(r.s, bx, by, o["height_m"] / 2 + 0.001, yaw)
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else None
    ctx = Ctx(mm, claw=getattr(r, "claw", None))
    dx, dy = case.get("land_offset", (0.0, 0.0))
    full = claw_mission(ctx, o["name"], (bx + dx, by + dy), tuple(C["home"]), C["alt_m"], obj_height_m=o.get("height_m"))
    k = next(i for i, s in enumerate(full.steps) if type(s).__name__ == "Legs" and s.pose == "crouch")
    steps = full.steps[:k + 1] + grasp_steps(controller, client)
    m = Mission(ctx, steps, full.flag)
    rec = Recorder(mm, r)
    gt0, t0 = None, time.monotonic()
    rec_out = {"case": case.get("id"), "controller": controller, "outcome": "error", "detail": ""}
    try:
        drive(r, mm, m, rec, seconds)
        gt0 = _box_gt(r) if gt0 is None else gt0
        lifted = m.status == "done"
        secured = bool(getattr(ctx.claw, "secured", False))
        held1 = bool(getattr(r.state(), "holding", False))
        b1 = _box_gt(r)
        if lifted:                                           # still held 5 s after the lift
            for _ in range(int(HOLD_AFTER_LIFT_S / 0.05)):
                r.step(0.05)
                mm.tick(0.05)
        b2 = _box_gt(r)
        o_obj = getattr(r, "obj", None)
        held2 = bool(o_obj.held) if o_obj is not None and hasattr(o_obj, "held") else bool(getattr(r.state(), "holding", False))
        rose = (b2[2] - (o["height_m"] / 2)) >= 0.005 if (b2 and gz) else held2
        tilt = math.degrees(max(abs(b1[3]), abs(b1[4]))) if b1 else 0.0
        moved = math.hypot(b1[0] - bx, b1[1] - by) if b1 else 0.0
        rec_out.update({
            "outcome": "success" if (lifted and held2 and rose) else "fail",
            "detail": f"{m.status}: {m.reason}"[:200], "secured": secured,
            "knocked_over": bool(tilt > 30.0 or (moved > 0.03 and not held1)),
            "dropped": bool(held1 and not held2),
            "false_secured": bool(secured and not held2),
            "vla_calls": getattr(steps[-1], "n_calls", None), "vla_shifts": getattr(steps[-1], "n_shifts", None),
            "vla_ms": [round(v, 1) for v in (client.ms if client is not None else [])],
            "time_s": round(time.monotonic() - t0, 1), "box_yaw_deg": case.get("box_yaw_deg", 0.0)})
        if client is not None:
            client.ms.clear()
    except Exception as e:                                   # noqa: BLE001 recorded, the eval goes on
        rec_out["detail"] = f"{type(e).__name__}: {e}"[:200]
    rec_out["run"] = os.environ.get("VLA_RUN", "")
    return rec_out


def run_eval_dry(make_backend, T=None, seconds=None, extra_flags=None):
    """mission_test.py --mission vla_eval --offline (the Gazebo runner's dry run): the 2 dev cases with the SCRIPTED
    controller on the numpy model (plumbing only: no policy server offline). Pass = both recorded without an error."""
    import yaml
    from pathlib import Path
    cs = yaml.safe_load((Path(__file__).resolve().parents[2] / "gurdy4_modes/config/vla_grasp_dev.yaml").read_text())["cases"]
    recs = [run_case(make_backend, c, "scripted", extra_flags=extra_flags) for c in cs]
    ok = all(r["outcome"] != "error" for r in recs)
    c = {"dev_cases_recorded": {"value": len(recs), "threshold": len(cs), "ok": ok, "unit": ""}}
    return {"test": "vla_eval_dry", "pass": ok, "diag": {"outcomes": [r["outcome"] for r in recs]},
            "episodes": {"dry": {"status": "done", "reason": "", "checks": c, "modes": [], "log": []}}}
