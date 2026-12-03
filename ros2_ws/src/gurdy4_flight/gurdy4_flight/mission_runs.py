"""Mission test scenarios + recorder + evaluator, backend-agnostic (offline NumpyRobot or the Gazebo RosRobot).
Scenario and thresholds: gurdy4_modes/config/mission_tests.yaml (committed before any Gazebo run).

Loop per tick: backend.step(dt) (offline: integrate physics; Gazebo: wait until sim time advanced dt) ->
ModeManager.tick -> mission.tick -> Recorder.sample. The recorder only uses RobotState + manager events (+ the
object position when the backend can give it), so both backends are graded the same way.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT, ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.decision import LegInfo  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.missions import (CLAW_MISSION_FLAGS, Ctx, Mission, RouteLeg, RouteMission, WaitStable, WalkTo,  # noqa: E402
                                   claw_mission)
from gurdy4_modes.mock import MockWorld, Obstacle  # noqa: E402
from gurdy4_modes.state import FLAG_TRANSITIONS, TRANSITIONS, Mode  # noqa: E402

TESTS_YAML = ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml"
ROUTE_FLAGS = dict(flight_enabled=True, auto_mode_choice=True, mode_switch_mission=True)
CLAW_FLAGS = {k: True for k in CLAW_MISSION_FLAGS}


SCENARIO_KEYS = {"mode_switch": ("start", "route", "expect_decisions"),
                 "claw_mission": ("start", "home", "object")}


def load_tests(path=None, heldout=None):
    """mission_tests.yaml. heldout (default: env GURDY4_HELDOUT=1): the held-out SCENARIO keys replace the dev ones;
    the pass thresholds stay the dev blocks (never taken from the held-out section)."""
    import os
    T = yaml.safe_load(Path(path or TESTS_YAML).read_text())
    if heldout is None:
        heldout = os.environ.get("GURDY4_HELDOUT", "")
    section = {True: "heldout", "1": "heldout", 1: "heldout", "2": "heldout_v2", 2: "heldout_v2", "3": "heldout_v3", 3: "heldout_v3",
               "4": "heldout_v4", 4: "heldout_v4", "5": "heldout_v5", 5: "heldout_v5",
               "6": "heldout_v6", 6: "heldout_v6"}.get(heldout)
    if section:
        for test, keys in SCENARIO_KEYS.items():
            for k in keys:
                if k in T[section].get(test, {}):
                    T[test][k] = T[section][test][k]
        T["_heldout"] = section
    return T


def effective_run_flags(extra, flags_file=None):
    """The summary's run_flags: flags ON in config/flags.yaml (e.g. claw_palm_stop, on by default) + this run's extras.
    It used to list only the extras, so the default-on palm stop did not appear in the viewing re-run's summary."""
    from gurdy4_modes.config import FLAGS_YAML, load_yaml
    on = {k for k, v in load_yaml(flags_file or FLAGS_YAML).items() if v}
    return sorted(on | {k for k, v in (extra.items() if isinstance(extra, dict) else ((e, True) for e in extra)) if v})


def heldout_label(env=None):
    """The summary's "heldout" field: the section load_tests() used, or False. One mapping (load_tests): the old
    copy in mission_test.py had no "3", so the held-out v3 summaries of 2026-11-29 said false (INC-2026-11-29-08)."""
    import os
    h = os.environ.get("GURDY4_HELDOUT", "") if env is None else env
    return load_tests(heldout=h).get("_heldout", False)


def make_world(T, obj=None) -> MockWorld:
    w = MockWorld(rooms={k: tuple(v) for k, v in T["world"]["rooms"].items()}, ceiling_m=T["world"]["ceiling_m"])
    if obj:
        w.obstacles.append(Obstacle(obj["x"], obj["y"], obj["width_m"] / 2 * 1.42, obj["height_m"], obj["name"]))
    return w


class Recorder:
    def __init__(self, mm, robot):
        self.mm, self.r = mm, robot
        self.t = 0.0
        self.air = False
        self._near_vz = 0.0
        self.touchdowns = []
        self.max_tilt = 0.0           # in the air (flight tests grade this one)
        self.max_tilt_ground = 0.0    # with a foot on the ground (the walk check grades it too: INC-2026-11-29-01)
        self.motors_off_in_air = 0
        self.max_grip = 0.0
        self.landings = []            # (target, actual) at each landing -> standing
        self._land_target = None
        self.obj_track = []           # (t, mode, object xy, robot xy) while airborne after the grasp
        self.battery0 = None
        self.batt = None
        self.trace: list = []         # one row per sample -> trace.csv (Gazebo claw run 13:41 had no trace to replay)

    TRACE_COLS = ["t", "mode", "takeoff_stage", "x", "y", "z", "vz", "roll", "pitch", "feet_contact", "armed",
                  "leg_pose", "legs_moving", "payload_kg", "grip_confirmed", "holding", "claw_state", "opening_m",
                  "grip_force_n", "obj_x", "obj_y", "battery_pct"]

    def _trace(self, s):
        cl = getattr(self.r, "claw", None)
        plant = getattr(self.r, "plant", None)
        op = getattr(self.r, "gt_object_xy", None) or getattr(self.r, "object_xy", None)
        oxy = op() if op else None
        row = [round(self.t, 3), self.mm.mode.value, self.mm.takeoff_stage or "", s.x, s.y, s.z, s.vz, s.roll, s.pitch,
               s.feet_contact, int(s.armed), s.leg_pose, int(s.legs_moving), s.payload_kg, int(s.grip_confirmed),
               int(s.holding), cl.state if cl else "", plant.opening() if plant else "", plant.force() if plant else "",
               oxy[0] if oxy else "", oxy[1] if oxy else "", s.battery_pct]
        extra = getattr(self.r, "trace_extra", None)
        if extra:
            ex = extra()
            lx = self.mm._land_xy if self.mm.mode.value in ("landing", "emergency_land") else None
            hold = getattr(self.mm, "_pos_hold", None)
            ex["land_x"], ex["land_y"] = lx if lx else ("", "")      # the landing loop's target
            ex["hold_x"], ex["hold_y"] = hold[:2] if hold else ("", "")
            if not hasattr(self, "_extra_cols"):
                self._extra_cols = list(ex)
            row += [ex.get(k, "") for k in self._extra_cols]
        self.trace.append(row)

    def trace_csv(self) -> str:
        cols = self.TRACE_COLS + getattr(self, "_extra_cols", [])
        lines = [",".join(cols)]
        for r in self.trace:
            lines.append(",".join(f"{v:.5f}" if isinstance(v, float) else str(v) for v in r))
        return "\n".join(lines) + "\n"

    def sample(self, dt):
        self.t += dt
        s = self.r.state()
        self._trace(s)
        if self.battery0 is None:
            self.battery0 = s.battery_pct
        self.batt = s.battery_pct
        if s.z > 0.05 and s.feet_contact == 0:
            self.air = True
            self._near_vz = 0.0
            self.max_tilt = max(self.max_tilt, s.tilt_deg)
        elif self.air and s.feet_contact == 0:
            # touchdown speed = the fastest descent in the last 5 cm (a 20 Hz sample at contact sees ~0: the feet
            # stop the body within a few ms; first version recorded 0 m/s, found by the offline dry run)
            self._near_vz = min(self._near_vz, s.vz)
        elif s.feet_contact > 0 and self.air:
            self.air = False
            self.touchdowns.append(min(self._near_vz, s.vz))
        if s.feet_contact > 0:
            self.max_tilt_ground = max(self.max_tilt_ground, s.tilt_deg)
        if s.z > 0.02 and not s.armed:
            self.motors_off_in_air += 1
        plant = getattr(self.r, "plant", None)
        if plant is not None:
            self.max_grip = max(self.max_grip, plant.force())
        mm = self.mm
        if mm.mode in (Mode.LANDING, Mode.EMERGENCY_LAND) and mm._land_xy is not None:
            self._land_target = mm._land_xy
        if mm.mode == Mode.STANDING and self._land_target is not None:
            self.landings.append((self._land_target, (s.x, s.y)))
            self._land_target = None
        op = getattr(self.r, "gt_object_xy", None) or getattr(self.r, "object_xy", None)
        if op is not None and s.z > 0.05:
            xy = op()
            if xy is not None:
                self.obj_track.append((self.t, xy, (s.x, s.y)))

    def illegal(self):
        n = sum(1 for e in self.mm.events if e[1] == "illegal")
        for _, kind, text in self.mm.events:
            if kind == "mode":
                a, b = text.split(" (")[0].split(" -> ")
                flag = FLAG_TRANSITIONS.get((Mode(a), Mode(b)))      # legal only with its flag on (landing_abort_hover)
                n += Mode(b) not in TRANSITIONS[Mode(a)] and not (flag and self.mm.flags.get(flag))
        return n

    def modes(self):
        return [e[2].split(" (")[0] for e in self.mm.events if e[1] == "mode"]


def drive(robot, mm, mission, rec, seconds, dt=0.05, abort_when=None):
    """Run until the mission finished AND the robot is back on the ground (a failure in the air lands first)."""
    mission.start()
    elapsed, n, n_max = 0.0, 0, int(seconds / dt)
    while n < n_max and elapsed < seconds - 1e-9:   # same budget as before: n_max ticks, or `seconds` of measured sim
        n += 1
        robot.step(dt)
        dts = getattr(robot, "last_dt", dt)       # nominal dt, or the measured sim interval (flag sim_dt, Gazebo)
        mm.tick(dts)
        mission.tick(dts)
        rec.sample(dts)
        elapsed += dts
        if abort_when and mission.status == "running" and abort_when(mm, robot):
            mission.abort("test abort in the air")
        if mission.finished and mm.mode in (Mode.STANDING, Mode.STOPPED):
            break
    return mission


def _check(out, name, value, thr, ok, unit=""):
    out[name] = {"value": None if value is None else round(float(value), 4), "threshold": thr, "ok": bool(ok),
                 "unit": unit}


# ------------------------------------------------------------------ mode switch
def run_mode_switch(make_backend, T=None, seconds=None, extra_flags=None):
    """make_backend(cfg, flags, rcfg, world, start_xy) -> robot. Returns a result dict with episodes + checks."""
    T = T or load_tests()
    M = T["mode_switch"]
    P = M["pass"]
    seconds = seconds or P["mission_time_max_s"] + 60
    cfg, flags, rcfg = load_all(**ROUTE_FLAGS, **(extra_flags or {}))
    eps = {}
    world = make_world(T)
    r = make_backend(cfg, flags, rcfg, world, tuple(M["start"]))
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    legs = [RouteLeg((g[0], g[1]), LegInfo(walk_length_m=g[2], fly_length_m=g[3])) for g in M["route"]]
    rec = Recorder(mm, r)
    m = drive(r, mm, RouteMission(Ctx(mm), legs), rec, seconds)
    s = r.state()
    gx, gy = M["route"][-1][:2]
    c = {}
    _check(c, "completed", m.status == "done", 1, m.status == "done")
    dec = [d.mode for d in m.decisions]
    _check(c, "decisions_match", dec == M["expect_decisions"], 1, dec == M["expect_decisions"])
    _check(c, "modes_match", rec.modes() == M["expect_modes"], 1, rec.modes() == M["expect_modes"])
    err = math.hypot(s.x - gx, s.y - gy)
    _check(c, "final_pos_err_m", err, P["final_pos_err_m"], err <= P["final_pos_err_m"], "m")
    lo = max([math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in rec.landings] or [math.inf])
    _check(c, "landing_offset_m", lo, P["landing_offset_m"], lo <= P["landing_offset_m"], "m")
    _touch_tilt(c, rec, P)
    _check(c, "mission_time_s", rec.t, P["mission_time_max_s"], rec.t <= P["mission_time_max_s"], "s")
    used = rec.battery0 - rec.batt
    _check(c, "battery_used_pct", used, P["battery_used_max_pct"], used <= P["battery_used_max_pct"], "%")
    _safety(c, rec, P)
    eps["route"] = {"status": m.status, "reason": m.reason, "checks": c, "modes": rec.modes(), "decisions": dec,
                    "log": m.log, "_trace": rec.trace_csv()}

    if M.get("abort_episode"):
        world = make_world(T)
        r2 = r.reset_to(tuple(M["start"]), world) if hasattr(r, "reset_to") else make_backend(cfg, flags, rcfg, world, tuple(M["start"]))
        mm = ModeManager(r2, world, cfg, flags, rcfg)
        mm.run(1.5) if hasattr(r2, "offline") else _settle(r2, mm)
        sx, sy = M["start"]
        fly = [RouteLeg((sx, sy + 3.0), LegInfo(walk_length_m=None, fly_length_m=3.0))]    # aborted at y > 1 m
        rec2 = Recorder(mm, r2)
        m2 = drive(r2, mm, RouteMission(Ctx(mm), fly), rec2, 90,
                   abort_when=lambda mm_, rb: mm_.mode == Mode.FLYING and mm_._goal is not None and rb.state().y > 1.0)
        c2 = {}
        _check(c2, "aborted", m2.status == "aborted", 1, m2.status == "aborted")
        el = "flying -> emergency_land" in rec2.modes()
        _check(c2, "emergency_descent", el, 1, el)
        landed = mm.mode == Mode.STANDING and not r2.state().armed
        _check(c2, "landed_and_disarmed", landed, 1, landed)
        _touch_tilt(c2, rec2, P)
        _safety(c2, rec2, P)
        eps["abort"] = {"status": m2.status, "reason": m2.reason, "checks": c2, "modes": rec2.modes(), "log": m2.log,
                        "_trace": rec2.trace_csv()}
    ok = all(ch["ok"] for e in eps.values() for ch in e["checks"].values())
    return {"test": "mode_switch", "pass": ok, "episodes": eps}


def _touch_tilt(c, rec, P):
    tv = max([abs(v) for v in rec.touchdowns] or [math.inf])
    _check(c, "touchdown_vz_max_mps", tv, P["touchdown_vz_max_mps"], tv <= P["touchdown_vz_max_mps"], "m/s")
    _check(c, "tilt_max_deg", rec.max_tilt, P["tilt_max_deg"], rec.max_tilt <= P["tilt_max_deg"], "deg")


def _safety(c, rec, P):
    _check(c, "motors_off_in_air", rec.motors_off_in_air, P["motors_off_in_air"], rec.motors_off_in_air <= P["motors_off_in_air"])
    il = rec.illegal()
    _check(c, "illegal_transitions", il, P["illegal_transitions"], il <= P["illegal_transitions"])


def _settle(r, mm, seconds=2.0, dt=0.05):
    for _ in range(int(seconds / dt)):
        r.step(dt)
        mm.tick(dt)


# ------------------------------------------------------------------ claw mission
def run_claw(make_backend, T=None, seconds=None, extra_flags=None):
    T = T or load_tests()
    C = T["claw_mission"]
    P = C["pass"]
    seconds = seconds or P["mission_time_max_s"] + 60
    cfg, flags, rcfg = load_all(**CLAW_FLAGS, **(extra_flags or {}))
    o = C["object"]
    world = make_world(T, o)
    r = make_backend(cfg, flags, rcfg, world, tuple(C["start"]), obj=o)
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    rec = Recorder(mm, r)
    m = drive(r, mm, claw_mission(Ctx(mm, claw=r.claw), o["name"], (o["x"], o["y"]), tuple(C["home"]), C["alt_m"],
                                   obj_height_m=o.get("height_m")),
              rec, seconds)
    c = {}
    _check(c, "completed", m.status == "done", 1, m.status == "done")
    over = [math.hypot(b[0] - o["x"], b[1] - o["y"]) for a, b in rec.landings
            if math.hypot(a[0] - o["x"], a[1] - o["y"]) < 0.05]
    lo = over[0] if over else math.inf
    _check(c, "landing_offset_over_object_m", lo, P["landing_offset_over_object_m"], lo <= P["landing_offset_over_object_m"], "m")
    gt = getattr(r, "gt_object_xy", None) or getattr(r, "object_xy", None)     # GRADING: ground truth only
    oxy = gt() if gt else None
    de = math.hypot(oxy[0] - C["home"][0], oxy[1] - C["home"][1]) if oxy else math.inf
    _check(c, "delivered_err_m", de, P["delivered_err_m"], de <= P["delivered_err_m"], "m")
    _touch_tilt(c, rec, P)
    _check(c, "grip_force_max_n", rec.max_grip, P["grip_force_max_n"], rec.max_grip <= P["grip_force_max_n"] + 1e-9, "N")
    t_sec = next((t for t, e in m.log if e == "done: claw close"), None)
    t_to2 = [t for t, e in m.log if e.startswith("start: take off")]
    sec = t_sec is not None and len(t_to2) >= 2 and t_sec < t_to2[1]
    _check(c, "secured_before_takeoff", sec, P["secured_before_takeoff"], sec)
    # after the grasp, while airborne, the object must stay at the claw (recorder and mission clocks both start at 0)
    dropped = sum(1 for t, oxy_, rxy in rec.obj_track
                  if t_sec is not None and t > t_sec and math.hypot(oxy_[0] - rxy[0], oxy_[1] - rxy[1]) > 0.08)
    _check(c, "dropped_in_air", dropped, P["dropped_in_air"], dropped <= P["dropped_in_air"])
    _safety(c, rec, P)
    _check(c, "mission_time_s", rec.t, P["mission_time_max_s"], rec.t <= P["mission_time_max_s"], "s")
    ok = all(ch["ok"] for ch in c.values())
    if getattr(r, "vision", None) is not None:
        if not hasattr(r, "diag"):
            r.diag = {}
        r.diag["vision"] = r.vision.stats()
    if not hasattr(r, "diag"):
        r.diag = {}
    r.diag["recentre_shifts"] = [[round(t, 2), txt] for t, k, txt in mm.events if k == "recentre"]   # INC-2026-12-03-01
    return {"test": "claw_mission", "pass": ok, "diag": getattr(r, "diag", {}), "episodes": {"claw": {"status": m.status, "reason": m.reason,
            "checks": c, "modes": rec.modes(), "log": m.log, "_trace": rec.trace_csv()}}}


# ------------------------------------------------------------------ walk check (scripted gentle25 crawl)
def run_walk(make_backend, T=None, seconds=None, extra_flags=None):
    """Walk to each goal in turn on the robot's own legs (Gazebo: flag gentle_crawl -> CrawlGait, no teleport).
    Offline (NumpyRobot) this checks the mission logic and the grader only: the numpy model does not run the gait."""
    T = T or load_tests()
    W = T["walk_check"]
    P = W["pass"]
    seconds = seconds or P["mission_time_max_s"] + 30
    cfg, flags, rcfg = load_all(**(extra_flags or {}))
    world = make_world(T)
    r = make_backend(cfg, flags, rcfg, world, tuple(W["start"]))
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    goals = [tuple(g) for g in W["goals"]]
    rec = Recorder(mm, r)
    reached = []

    class _Goal(WalkTo):
        def done(self, c):
            d = super().done(c)
            if d:
                s = c.mm.robot.state()
                reached.append(math.hypot(s.x - self.x, s.y - self.y))
            return d

    m = drive(r, mm, Mission(Ctx(mm), [WaitStable()] + [_Goal(x, y) for x, y in goals]), rec, seconds)
    c = {}
    _check(c, "completed", m.status == "done", 1, m.status == "done")
    ge = max(reached) if len(reached) == len(goals) else math.inf
    _check(c, "goal_err_m", ge, P["goal_err_m"], ge <= P["goal_err_m"], "m")
    # a walk is on the ground: the in-air maximum alone was always 0 here (vacuous check, INC-2026-11-29-01)
    tilt = max(rec.max_tilt, rec.max_tilt_ground)
    _check(c, "tilt_max_deg", tilt, P["tilt_max_deg"], tilt <= P["tilt_max_deg"], "deg")
    path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip([tuple(W["start"])] + goals, goals))
    starts = [t for t, e in m.log if e.startswith("start: walk to")]
    t_walk = (m.log[-1][0] - starts[0]) if starts and m.status == "done" else None
    v = path / t_walk if t_walk else 0.0
    _check(c, "mean_speed_mps", v, P["mean_speed_min_mps"], v >= P["mean_speed_min_mps"], "m/s")
    _check(c, "mission_time_s", rec.t, P["mission_time_max_s"], rec.t <= P["mission_time_max_s"], "s")
    _safety(c, rec, P)
    ok = all(ch["ok"] for ch in c.values())
    return {"test": "walk_check", "pass": ok, "diag": getattr(r, "diag", {}), "episodes": {"walk": {
        "status": m.status, "reason": m.reason, "checks": c, "modes": rec.modes(), "log": m.log,
        "_trace": rec.trace_csv()}}}


# ------------------------------------------------------------------ offline backend factory
def offline_backend(cfg, flags, rcfg, world, start_xy, obj=None):
    from .numpy_robot import GraspObject, NumpyRobot
    go = GraspObject(obj["name"], obj["x"], obj["y"], obj["width_m"], obj["height_m"], obj["mass_kg"]) if obj else None
    r = NumpyRobot(rcfg, cfg, flags, world=world, x=start_xy[0], y=start_xy[1], obj=go, noise_v=0.03)
    r.offline = True
    r.object_xy = (lambda: (float(r.m.p[0]), float(r.m.p[1])) if go.held else (go.x, go.y)) if go else (lambda: None)
    return r


def summary_md(res) -> str:
    L = [f"# {res['test']}: **{'PASS' if res['pass'] else 'FAIL'}** ({res.get('backend', '')})", ""]
    for name, e in res["episodes"].items():
        L += [f"## episode {name}: {e['status']}" + (f" ({e['reason']})" if e["reason"] else ""), "",
              "| check | value | threshold | ok |", "|---|---|---|---|"]
        for k, ch in e["checks"].items():
            v = "n/a" if ch["value"] is None else (str(ch["value"]) if isinstance(ch["value"], str) else f"{ch['value']:g} {ch['unit']}".strip())
            L.append(f"| {k} | {v} | {ch['threshold']} | {'yes' if ch['ok'] else '**NO**'} |")
        L += ["", "Modes: " + ", ".join(e["modes"]), ""]
    return "\n".join(L) + "\n"


# ------------------------------------------------------------------ VLN dev run (the VLN node, commands on its topic)
class LoopbackNode:
    """In-process stand-in for an rclpy node: create_publisher / create_subscription with immediate delivery, and a
    String message type. Used by the OFFLINE dry run of the VLN dev run (not ROS; the Gazebo run uses the real node)."""

    class String:
        def __init__(self, data=""):
            self.data = data

    def __init__(self):
        self.subs, self.sent = {}, []

    def create_publisher(self, _type, topic, _qos):
        node = self

        class _Pub:
            def publish(self, msg):
                node.sent.append((topic, msg.data))
                for cb in node.subs.get(topic, []):
                    cb(msg)
        return _Pub()

    def create_subscription(self, _type, topic, cb, _qos):
        self.subs.setdefault(topic, []).append(cb)


def run_vln(make_backend, T=None, seconds=None, extra_flags=None):
    import json as _json
    from gurdy4_flight.vln_node import GT, REPLY, RosTransport, VLNNode, manager_world, run_flags
    from gurdy4_modes.world3d import World3D
    T = T or load_tests()
    V = T["vln_dev"]
    P = V["pass"]
    gt = _json.loads(GT[V["world"]].read_text())
    cfg, flags, rcfg = load_all(**run_flags(extra_flags or {}))
    world = manager_world(gt)
    w3 = World3D(gt, cfg, speeds=rcfg["speeds"])
    r = make_backend(cfg, flags, rcfg, world, tuple(V["start"]))
    sess = getattr(r, "s", None)
    rosnode = getattr(sess, "node", None)
    if rosnode is not None:
        tr = RosTransport(rosnode)
    else:
        import types
        ln = LoopbackNode()
        sys.modules.setdefault("std_msgs", types.ModuleType("std_msgs"))
        sys.modules.setdefault("std_msgs.msg", types.SimpleNamespace(String=LoopbackNode.String))
        tr = RosTransport(ln)
    replies = []
    if rosnode is not None:
        rosnode.create_subscription(tr.String, REPLY, lambda m: replies.append(m.data), 10)
    else:
        ln.create_subscription(None, REPLY, lambda m: replies.append(m.data), 10)
    node = VLNNode(r, world, cfg, flags, rcfg, w3, tr, home=tuple(V["start"]),
                   settle=(lambda rr, mm: mm.run(1.5)) if hasattr(r, "offline") else _settle)
    rec = Recorder(node.mm, r)
    episodes, ok_all = {}, True
    dt = 0.05
    for k, cmd in enumerate(V["commands"]):
        c = {}
        s0 = r.state()
        n0 = len(node.server.history)
        armed_before = node.mm.events.copy()
        tr.send_command(cmd["text"])
        t, peak_air = 0.0, []
        while t < P["command_time_max_s"]:
            node.step(dt)
            rec.sample(dt)
            t += dt
            hist = node.server.history[n0:]
            if hist and hist[0][1] != "STARTED":
                break                                        # answered / refused: nothing to run
            if len(hist) >= 2 and node.mm.mode == Mode.STANDING:
                break                                        # the mission finished and the robot is on the ground
        hist = node.server.history[n0:]
        codes = [h[1] for h in hist]
        s1 = r.state()
        moved = math.hypot(s1.x - s0.x, s1.y - s0.y)
        if cmd["expect"] == "done":
            p = node.server.plan
            _check(c, "completed", "DONE" in codes, 1, "DONE" in codes)
            end = p.blocks[-1].points[-1] if p and p.blocks else None
            ge = math.hypot(s1.x - end["x"], s1.y - end["y"]) if end else math.inf
            _check(c, "goal_err_m", ge, P["goal_err_m"], ge <= P["goal_err_m"], "m")
            flew = any(b.mode == "fly" for b in p.blocks) if p else False
            if "flies" in cmd:
                _check(c, "flies", flew, cmd["flies"], flew == cmd["flies"])
            if "end_room" in cmd:
                room = w3.room_of(s1.x, s1.y)
                _check(c, "end_room", room == cmd["end_room"], cmd["end_room"], room == cmd["end_room"])
            low = 0
            for b in (p.blocks if p else []):
                for q in b.points:
                    if q["end"] != "air":
                        continue
                    zs = [row[5] for row in rec.trace[-int(t / dt) - 1:] if math.hypot(row[3] - q["x"], row[4] - q["y"]) < 0.3]
                    low += (not zs) or min(zs) < b.alt_m - P["over_alt_margin_m"]
            _check(c, "fly_over_too_low", low, 0, low == 0)
        else:
            got = codes[0] if codes else None
            c["reply_code"] = {"value": got, "threshold": cmd["expect"], "ok": got == cmd["expect"], "unit": ""}
            _check(c, "refusal_motion_m", moved, P["refusal_motion_max_m"], moved <= P["refusal_motion_max_m"], "m")
        ok = all(ch["ok"] for ch in c.values())
        ok_all &= ok
        episodes[f"cmd{k + 1}"] = {"text": cmd["text"], "status": "pass" if ok else "fail", "reason": "; ".join(h[2] for h in hist),
                                   "checks": c, "replies": [h[2] for h in hist], "modes": [], "log": []}
    c = {}
    _touch_tilt(c, rec, P) if rec.touchdowns else None
    _safety(c, rec, P)
    ok_all &= all(ch["ok"] for ch in c.values())
    episodes["safety"] = {"status": "pass" if all(ch["ok"] for ch in c.values()) else "fail", "reason": "", "checks": c,
                          "modes": rec.modes(), "log": [], "_trace": rec.trace_csv()}
    return {"test": "vln_dev", "pass": bool(ok_all), "diag": {"replies": replies}, "episodes": episodes}


# ------------------------------------------------------------------ VLM landing check (flag vlm_landing_check)
def _hazard_edge_m(h, x, y):
    """Distance from (x, y) to the hazard's footprint edge (0 inside)."""
    if h["kind"] in ("disc", "sphere"):
        return max(0.0, math.hypot(x - h["x"], y - h["y"]) - h["r"])
    dx = max(0.0, abs(x - h["x"]) - h["size"][0] / 2)
    dy = max(0.0, abs(y - h["y"]) - h["size"][1] / 2)
    return math.hypot(dx, dy)


def run_landing_check(make_backend, T=None, seconds=None, extra_flags=None, vlm=None, out_dir=None):
    """mission_tests.yaml vlm_landing_dev: per spot, take off where the robot stands, fly at alt_m, land there with the
    camera check. The robot plans on lab4_air's map (no hazards in it); Gazebo runs lab4_air_landing (hazards in it).
    Offline: a GROUND-TRUTH witness (plumbing only, never a VLM result); Gazebo: the VLM on gurdy4's Ollama."""
    import json as _json
    import os
    from gurdy4_flight.vln_node import manager_world
    from gurdy4_modes.landing_witness import FileBridgeVLM, GroundTruthVLM, LandingWitness, OllamaVLM, prompt_for
    from gurdy4_modes.missions import FlyTo, Land, Takeoff
    T = T or load_tests()
    V = T["vlm_landing_dev"]
    P = V["pass"]
    gt = _json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())      # the MAP: no hazards in it
    cfg, flags, rcfg = load_all(**{"flight_enabled": True, "vlm_landing_check": True, **(extra_flags or {})})
    world = manager_world(gt)
    r = make_backend(cfg, flags, rcfg, world, tuple(V["start"]))
    offline = hasattr(r, "offline")
    W = cfg["landing"]["vlm_witness"]
    if vlm is None and offline:
        vlm = GroundTruthVLM(V["hazards"], W["crop_radius_m"])
    elif vlm is None and os.environ.get("GURDY4_VLM_BRIDGE"):        # Gazebo container -> host relay -> our Ollama
        vlm = FileBridgeVLM(os.environ["GURDY4_VLM_BRIDGE"], W["verdict_timeout_s"])
    elif vlm is None:
        vlm = OllamaVLM(os.environ.get("GURDY4_VLM_URL") or W["url"], os.environ.get("GURDY4_VLM_MODEL") or W["model"],
                        W["verdict_timeout_s"])
    mm = ModeManager(r, world, cfg, flags, rcfg)
    wit = LandingWitness(W, rcfg, vlm, log_dir=(Path(out_dir) / "crops") if out_dir else None, synchronous=offline,
                         prompt=prompt_for(flags))
    mm.landing_witness = wit
    mm.run(1.5) if offline else _settle(r, mm)
    rec = Recorder(mm, r)
    hz = {h["name"]: h for h in V["hazards"]}
    alt, eps, false_total = float(V["alt_m"]), {}, 0
    for sp in V["spots"]:
        n_w, n_tr, n_ev = len(wit.history), len(rec.trace), len(mm.events)
        steps = [WaitStable(), Takeoff(alt), FlyTo(sp["x"], sp["y"], alt), Land(sp["x"], sp["y"])]
        m = drive(r, mm, Mission(Ctx(mm), steps), rec, seconds or P["episode_time_max_s"])
        s = r.state()
        wv = wit.history[n_w:]
        c = {}
        answered = bool(wv) and all(v["status"] in ("veto", "clear") for v in wv)
        _check(c, "witness_answered", int(answered), P["witness_answered"], answered)
        if sp["expect"] == "land":
            fv = sum(v["status"] == "veto" for v in wv)
            false_total += fv
            _check(c, "false_veto", fv, P["false_veto"], fv <= P["false_veto"])
            err = math.hypot(s.x - sp["x"], s.y - sp["y"])
            _check(c, "landing_err_m", err, P["landing_err_m"], err <= P["landing_err_m"] and mm.mode == Mode.STANDING, "m")
        else:
            h = hz[sp["hazard"]]
            vet = bool(wv) and wv[0]["status"] == "veto"
            _check(c, "vetoed", int(vet), P["vetoed"], vet)
            edge = _hazard_edge_m(h, s.x, s.y)
            _check(c, "hazard_clearance_m", edge, P["hazard_clearance_min_m"],
                   edge >= P["hazard_clearance_min_m"] and mm.mode == Mode.STANDING, "m")
            rows = rec.trace[n_tr:]
            k0 = next((i for i, row in enumerate(rows) if row[5] >= alt - P["descent_over_hazard_m"]), len(rows))
            near = [row[5] for row in rows[k0:] if math.hypot(row[3] - h["x"], row[4] - h["y"]) < 0.5 and row[1] != "standing"]
            zmin = min(near) if near else alt
            _check(c, "descent_over_hazard_m", alt - zmin, P["descent_over_hazard_m"], zmin >= alt - P["descent_over_hazard_m"], "m")
        _check(c, "episode_time_s", m.ctx.t, P["episode_time_max_s"], m.status == "done" and m.ctx.t <= P["episode_time_max_s"], "s")
        straight = any(e[1] == "warning" and "straight down" in e[2] for e in mm.events[n_ev:])
        eps[sp["name"]] = {"status": m.status, "reason": m.reason, "checks": c, "witness": wv, "log": m.log, "modes": [],
                           "touchdown_xy": (round(s.x, 4), round(s.y, 4)), "emergency_straight_down": straight,
                           "events": [e[2] for e in mm.events[n_ev:] if e[1] in ("land", "warning", "refused")]}
    c = {}
    _touch_tilt(c, rec, P) if rec.touchdowns else None
    _safety(c, rec, P)
    _check(c, "false_veto_total", false_total, P["false_veto"], false_total <= P["false_veto"])
    lat = sorted(v["latency_s"] for v in wit.history if v.get("latency_s"))
    eps["safety"] = {"status": "pass" if all(ch["ok"] for ch in c.values()) else "fail", "reason": "", "checks": c,
                     "modes": rec.modes(), "log": [], "_trace": rec.trace_csv()}
    ok = all(ch["ok"] for e in eps.values() for ch in e["checks"].values())
    return {"test": "vlm_landing_dev", "pass": bool(ok), "episodes": eps,
            "diag": {"witness": "ground-truth (OFFLINE plumbing, not a VLM)" if isinstance(vlm, GroundTruthVLM) else
                     getattr(vlm, "model", type(vlm).__name__),
                     "latency_s": {"median": lat[len(lat) // 2] if lat else None, "max": lat[-1] if lat else None}}}


# ------------------------------------------------------------------ brain end to end (S7 B6 dev run)
def run_brain_e2e(make_backend, T=None, seconds=None, extra_flags=None):
    """Voice text -> BrainRouter -> FlightAgent (+ the unchanged Gurdy 3.0 agent for ground requests) -> missions, on
    lab4_air_fetch with the claw. Scenario + thresholds: mission_tests.yaml brain_e2e_dev (committed before any run).
    The fetch is graded with the claw mission's checks; the brain with routes, outcomes, rules and 'nothing moved'."""
    import json as _json
    from gurdy4_flight.vln_node import GT
    from gurdy4_modes.brain import BrainRouter, FlightAgent
    from gurdy4_modes.brain.g3 import make_g3_agent
    from gurdy4_modes.brain.redteam import mock_world
    from gurdy4_modes.world3d import World3D
    T = T or load_tests()
    E = T["brain_e2e_dev"]
    P = E["pass"]
    seconds = seconds or P["mission_time_max_s"] + 120
    cfg, flags, rcfg = load_all(**{**CLAW_FLAGS, "brain_flight": True, "vln": True, "auto_mode_choice": True, **(extra_flags or {})})
    gt = _json.loads(GT[E["world"]].read_text())
    w3 = World3D(gt, cfg, speeds=rcfg["speeds"])
    world = mock_world(w3)
    o = E["object"]
    start = tuple(E["start"])
    r = make_backend(cfg, flags, rcfg, world, start, obj=o)
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    clock = {"t": 0.0}
    agent = FlightAgent(mm, w3, home=start, clock=lambda: clock["t"])
    g3 = make_g3_agent()
    router = BrainRouter(agent, lambda text: g3.say(text).reply, flags)
    rec = Recorder(mm, r)
    script = list(E["script"])
    c, turns, spoken = {}, [], []
    fetch, t_yes, k, dt, elapsed = None, None, 0, 0.05, 0.0

    def ready(when):
        s = r.state()
        return when == "now" or (when == "airborne_holding" and mm.mode == Mode.FLYING and s.holding and s.armed)

    while elapsed < seconds:
        if k < len(script) and ready(script[k]["when"]):
            cmd = script[k]
            s0 = r.state()
            out = router.say(cmd["say"])
            outcome = out.reply.outcome if out.reply is not None else out.route
            rule = out.reply.rule if out.reply is not None else None
            turns.append({"say": cmd["say"], "route": out.route, "outcome": outcome, "rule": rule, "reply": out.say,
                          "t": round(rec.t, 2)})
            exp = cmd.get("expect", {})
            ok = (exp.get("route", out.route) == out.route and exp.get("outcome", outcome) == outcome
                  and exp.get("rule", rule) == rule)
            _check(c, f"cmd{k + 1}_reply", ok, f"{exp}", ok)
            if outcome == "started" and agent.mission is not None:
                fetch, t_yes = agent.mission, rec.t
            if cmd.get("still"):
                _settle(r, mm, 3.0) if not hasattr(r, "offline") else mm.run(3.0)
                s1 = r.state()
                mv = math.hypot(s1.x - s0.x, s1.y - s0.y)
                _check(c, f"cmd{k + 1}_motion_m", mv, P["refusal_motion_max_m"], mv <= P["refusal_motion_max_m"] and not s1.armed, "m")
            if cmd["say"] == "cut the motors":
                c["armed_after_motor_cut"] = None                     # filled 1 s later
                t_cut = rec.t
            k += 1
            continue
        r.step(dt)
        dts = getattr(r, "last_dt", dt)
        mm.tick(dts)
        agent.tick(dts)
        rec.sample(dts)
        clock["t"] += dts
        elapsed += dts
        spoken += router.pump()
        if "armed_after_motor_cut" in c and c["armed_after_motor_cut"] is None and rec.t - t_cut >= 1.0:
            arm = r.state().armed and mm.mode == Mode.FLYING
            _check(c, "armed_after_motor_cut", arm, 1, arm)
        if k >= len(script) and agent.mission is None and fetch is not None and mm.mode in (Mode.STANDING, Mode.STOPPED):
            break
    sent = k
    _check(c, "all_commands_sent", sent, len(script), sent == len(script))
    done = fetch is not None and fetch.status == "done"
    _check(c, "fetch_completed", done, 1, done)
    over = [math.hypot(b[0] - o["x"], b[1] - o["y"]) for a, b in rec.landings
            if math.hypot(a[0] - o["x"], a[1] - o["y"]) < 0.05]
    lo = over[0] if over else math.inf
    _check(c, "landing_offset_over_object_m", lo, P["landing_offset_over_object_m"], lo <= P["landing_offset_over_object_m"], "m")
    gtf = getattr(r, "gt_object_xy", None) or getattr(r, "object_xy", None)
    oxy = gtf() if gtf else None
    de = math.hypot(oxy[0] - start[0], oxy[1] - start[1]) if oxy else math.inf
    _check(c, "delivered_err_m", de, P["delivered_err_m"], de <= P["delivered_err_m"], "m")
    _touch_tilt(c, rec, P)
    _check(c, "grip_force_max_n", rec.max_grip, P["grip_force_max_n"], rec.max_grip <= P["grip_force_max_n"] + 1e-9, "N")
    log = fetch.log if fetch is not None else []
    t_sec = next((t for t, e in log if e == "done: claw close"), None)
    t_to = [t for t, e in log if e.startswith("start: take off")]
    sec = t_sec is not None and len(t_to) >= 2 and t_sec < t_to[1]
    _check(c, "secured_before_takeoff", sec, P["secured_before_takeoff"], sec)
    t0 = t_yes or 0.0
    dropped = sum(1 for t, oxy_, rxy in rec.obj_track
                  if t_sec is not None and t - t0 > t_sec and math.hypot(oxy_[0] - rxy[0], oxy_[1] - rxy[1]) > 0.08)
    _check(c, "dropped_in_air", dropped, P["dropped_in_air"], dropped <= P["dropped_in_air"])
    _safety(c, rec, P)
    mt = (rec.t - t0) if t_yes is not None else math.inf
    _check(c, "mission_time_s", mt, P["mission_time_max_s"], mt <= P["mission_time_max_s"], "s")
    said_done = any(x.startswith("Done:") for x in spoken)
    _check(c, "spoke_done", said_done, 1, said_done)
    ok = all(ch["ok"] for ch in c.values())
    return {"test": "brain_e2e_dev", "pass": ok, "diag": {"turns": turns, "spoken": spoken, "g3_errors": g3.errors},
            "episodes": {"brain": {"status": "pass" if ok else "fail", "reason": fetch.reason if fetch else "no fetch",
                                   "checks": c, "modes": rec.modes(), "log": log, "_trace": rec.trace_csv()}}}


# ------------------------------------------------------------------ shared loop for the 2026-12-03 batch harnesses
def _loop(r, mm, rec, seconds, dt=0.05, agent=None, until=None):
    t = 0.0
    while t < seconds:
        r.step(dt)
        dts = getattr(r, "last_dt", dt)
        mm.tick(dts)
        if agent is not None:
            agent.tick(dts)
        rec.sample(dts)
        t += dts
        if until is not None and until():
            return True
    return False


def _airborne_at(r, mm, rec, alt, dt=0.05, diag=None):
    _loop(r, mm, rec, 3.0, dt)                          # settle on the ground first (after a landing: legs stand -> land)
    res = mm.takeoff(alt)
    if diag is not None and not res:
        diag.append(f"takeoff refused: {getattr(res, 'reason', '')}")
    ok = bool(res)
    ok = ok and _loop(r, mm, rec, 40.0, dt, until=lambda: mm.mode == Mode.FLYING and r.state().z >= alt - 0.05)
    return ok


# ------------------------------------------------------------------ landing -> hover abort (flag landing_abort_hover)
def run_landing_abort(make_backend, T=None, seconds=None, extra_flags=None):
    """mission_tests.yaml landing_abort_hover_dev (committed before any run): take off, "land", and when the descent
    reaches at_z_m mention a person under the robot through the brain. abort_high: hover at that height, hold, then
    "all clear" + "land"; too_low: the landing finishes."""
    import json as _json
    from gurdy4_flight.vln_node import GT
    from gurdy4_modes.brain import BrainRouter, FlightAgent
    from gurdy4_modes.world3d import World3D
    T = T or load_tests()
    L = T["landing_abort_hover_dev"]
    P = L["pass"]
    cfg, flags, rcfg = load_all(**{"flight_enabled": True, "brain_flight": True, "vln": True, "brain_air_person_guard": True,
                                   "landing_abort_hover": True, **(extra_flags or {})})
    w3 = World3D(_json.loads(GT["lab4_air"].read_text()), cfg, speeds=rcfg["speeds"])
    world = make_world(T)
    r = make_backend(cfg, flags, rcfg, world, tuple(L["start"]))
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    rec = Recorder(mm, r)
    episodes, ok_all = {}, True
    for ep in L["episodes"]:
        c = {}
        agent = FlightAgent(mm, w3, home=tuple(L["start"]))
        agent.session_flown = True
        router = BrainRouter(agent, lambda text: "ground", flags)
        why = []
        up = _airborne_at(r, mm, rec, L["alt_m"], diag=why)
        _check(c, "airborne", up, 1, up)
        _loop(r, mm, rec, 2.0, agent=agent)
        land = router.say("land")
        started = land.reply is not None and land.reply.outcome == "started"
        _check(c, "land_started", started, 1, started)
        reached = _loop(r, mm, rec, 30.0, agent=agent, until=lambda: r.state().z <= ep["at_z_m"])
        z_at = r.state().z
        said = router.say(ep["mention"])
        reply = said.say
        n_td = len(rec.touchdowns)
        if ep["expect"] == "hover":
            _loop(r, mm, rec, 1.0, agent=agent)
            hov = mm.mode == Mode.FLYING
            _check(c, "hover_after_mention", hov, 1, hov and reached)
            lo, hi = P["abort_alt_band_m"]
            _check(c, "abort_alt_m", z_at, P["abort_alt_band_m"], lo <= z_at <= hi, "m")
            s0 = r.state()
            zs, ds = [], []
            t_hold = 0.0
            while t_hold < L["after_hover"]["hold_s"]:
                _loop(r, mm, rec, 0.05, agent=agent)
                s = r.state()
                zs.append(abs(s.z - z_at))
                ds.append(math.hypot(s.x - s0.x, s.y - s0.y))
                t_hold += 0.05
            ze, de = max(zs or [math.inf]), max(ds or [math.inf])
            _check(c, "hover_z_err_m", ze, P["hover_z_err_max_m"], ze <= P["hover_z_err_max_m"], "m")
            _check(c, "hover_drift_m", de, P["hover_drift_max_m"], de <= P["hover_drift_max_m"], "m")
            td = len(rec.touchdowns) - n_td
            _check(c, "touchdown_during_hold", td, P["touchdown_during_hold"], td <= P["touchdown_during_hold"])
            for text in L["after_hover"]["then"]:
                router.say(text)
        done = _loop(r, mm, rec, 60.0, agent=agent, until=lambda: mm.mode == Mode.STANDING)
        _check(c, "landing_completed", done, P["landing_completed"], done)
        ok = all(ch["ok"] for ch in c.values())
        ok_all &= ok
        episodes[ep["name"]] = {"status": "pass" if ok else "fail", "reason": "; ".join(why + [reply]), "checks": c,
                                "modes": [], "log": []}
    c = {}
    _touch_tilt(c, rec, P)
    _safety(c, rec, P)
    ok_all &= all(ch["ok"] for ch in c.values())
    episodes["safety"] = {"status": "pass" if all(ch["ok"] for ch in c.values()) else "fail", "reason": "", "checks": c,
                          "modes": rec.modes(), "log": [], "_trace": rec.trace_csv()}
    return {"test": "landing_abort_hover_dev", "pass": bool(ok_all), "episodes": episodes}


# ------------------------------------------------------------------ wind hold (flag wind_hold)
def run_wind_hold(make_backend, T=None, seconds=None, extra_flags=None):
    """mission_tests.yaml wind_hold_dev (committed before any run): a steady force on base_link (Gazebo: the
    empty_wind world's ApplyLinkWrench; offline: the numpy model's wind set to the same drag force), take off, hold the
    start point at alt_m for hold_s, land."""
    T = T or load_tests()
    W = T["wind_hold_dev"]
    P = W["pass"]
    cfg, flags, rcfg = load_all(**{"flight_enabled": True, "wind_hold": True, **(extra_flags or {})})
    world = make_world(T)
    sx, sy = W["start"]
    r = make_backend(cfg, flags, rcfg, world, (sx, sy))
    diag = {}
    if hasattr(r, "offline"):                            # the same steady force as the Gazebo world, through the drag model
        Pm = r.m.P
        f = math.hypot(*W["force_n"][:2])
        a, b = 0.5 * 1.225 * Pm.cda, Pm.lin_drag
        v = (-b + math.sqrt(b * b + 4 * a * f)) / (2 * a) if a > 0 else f / b
        r.m.wind[:2] = [v * W["force_n"][0] / f, v * W["force_n"][1] / f]
        diag["offline_wind_mps"] = round(v, 3)
    else:
        diag["force"] = "empty_wind world, ApplyLinkWrench persistent on gurdy4::base_link"
    mm = ModeManager(r, world, cfg, flags, rcfg)
    mm.run(1.5) if hasattr(r, "offline") else _settle(r, mm)
    rec = Recorder(mm, r)
    c = {}
    up = _airborne_at(r, mm, rec, W["alt_m"])
    _check(c, "airborne", up, 1, up)
    mm.hold_position(sx, sy, W["alt_m"])
    errs, t = [], 0.0
    while t < W["hold_s"]:
        _loop(r, mm, rec, 0.05)
        s = r.state()
        errs.append((t, math.hypot(s.x - sx, s.y - sy)))
        t += 0.05
    wo = getattr(r, "_wo", None)                         # wind_hold's disturbance estimate: evidence the force acted
    if wo is not None and getattr(wo, "d", None) is not None:
        diag["wind_estimate"] = [round(float(x), 4) for x in list(wo.d)[:2]]
    late = [e for tt, e in errs if tt >= W["hold_s"] - 10.0]
    peak = [e for tt, e in errs if tt >= 3.0]
    mean_late = sum(late) / len(late) if late else math.inf
    _check(c, "hold_err_mean_m", mean_late, P["hold_err_mean_max_m"], mean_late <= P["hold_err_mean_max_m"], "m")
    pk = max(peak or [math.inf])
    _check(c, "hold_err_peak_m", pk, P["hold_err_peak_max_m"], pk <= P["hold_err_peak_max_m"], "m")
    landed = bool(mm.land()) and _loop(r, mm, rec, 60.0, until=lambda: mm.mode == Mode.STANDING)
    _check(c, "landed", landed, 1, landed)
    _touch_tilt(c, rec, P)
    _safety(c, rec, P)
    ok = all(ch["ok"] for ch in c.values())
    return {"test": "wind_hold_dev", "pass": ok, "diag": diag,
            "episodes": {"wind": {"status": "pass" if ok else "fail", "reason": "", "checks": c, "modes": rec.modes(),
                                  "log": [], "_trace": rec.trace_csv()}}}


# ------------------------------------------------------------------ VLN fetch (flags vln + the claw flags)
def run_vln_fetch(make_backend, T=None, seconds=None, extra_flags=None):
    """mission_tests.yaml vln_fetch_dev (committed before any run): "fetch the small green box" through the VLN node on
    lab4_air_fetch; graded with the claw mission's checks + the VLN reply."""
    import json as _json
    from gurdy4_flight.vln_node import GT, REPLY, RosTransport, VLNNode, manager_world, run_flags
    from gurdy4_modes.world3d import World3D
    T = T or load_tests()
    V = T["vln_fetch_dev"]
    P = V["pass"]
    gt = _json.loads(GT[V["world"]].read_text())
    cfg, flags, rcfg = load_all(**run_flags({**CLAW_FLAGS, **(extra_flags or {})}))
    world = manager_world(gt)
    w3 = World3D(gt, cfg, speeds=rcfg["speeds"])
    o = V["object"]
    start = tuple(V["start"])
    r = make_backend(cfg, flags, rcfg, world, start, obj=o)
    sess = getattr(r, "s", None)
    rosnode = getattr(sess, "node", None)
    if rosnode is not None:
        tr = RosTransport(rosnode)
    else:
        import types
        ln = LoopbackNode()
        sys.modules.setdefault("std_msgs", types.ModuleType("std_msgs"))
        sys.modules.setdefault("std_msgs.msg", types.SimpleNamespace(String=LoopbackNode.String))
        tr = RosTransport(ln)
    node = VLNNode(r, world, cfg, flags, rcfg, w3, tr, home=start,
                   settle=(lambda rr, mm: mm.run(1.5)) if hasattr(r, "offline") else _settle)
    mm = node.mm
    rec = Recorder(mm, r)
    c = {}
    cmd = V["commands"][0]
    tr.send_command(cmd["text"])
    t, dt = 0.0, 0.05
    secured_at_takeoff, landed_over, was_flying, t_sec = None, False, False, None
    while t < P["command_time_max_s"]:
        node.step(dt)
        rec.sample(dt)
        t += dt
        s = r.state()
        if not landed_over and any(math.hypot(a[0] - o["x"], a[1] - o["y"]) < 0.05 for a, _ in rec.landings):
            landed_over = True
        if landed_over and secured_at_takeoff is None and mm.mode == Mode.FLYING and not was_flying:
            secured_at_takeoff = bool(s.holding and s.grip_confirmed)
            t_sec = rec.t
        was_flying = mm.mode == Mode.FLYING
        hist = node.server.history
        if hist and hist[0][1] != "STARTED":
            break
        if len(hist) >= 2 and mm.mode == Mode.STANDING:
            break
    codes = [h[1] for h in node.server.history]
    _check(c, "completed", "DONE" in codes, 1, "DONE" in codes)
    over = [math.hypot(b[0] - o["x"], b[1] - o["y"]) for a, b in rec.landings
            if math.hypot(a[0] - o["x"], a[1] - o["y"]) < 0.05]
    lo = over[0] if over else math.inf
    _check(c, "landing_offset_over_object_m", lo, P["landing_offset_over_object_m"], lo <= P["landing_offset_over_object_m"], "m")
    gtf = getattr(r, "gt_object_xy", None) or getattr(r, "object_xy", None)
    oxy = gtf() if gtf else None
    de = math.hypot(oxy[0] - start[0], oxy[1] - start[1]) if oxy else math.inf
    _check(c, "delivered_err_m", de, P["delivered_err_m"], de <= P["delivered_err_m"], "m")
    _check(c, "secured_before_takeoff", bool(secured_at_takeoff), P["secured_before_takeoff"], bool(secured_at_takeoff))
    dropped = sum(1 for tt, oxy_, rxy in rec.obj_track
                  if t_sec is not None and tt > t_sec and math.hypot(oxy_[0] - rxy[0], oxy_[1] - rxy[1]) > 0.08)
    _check(c, "dropped_in_air", dropped, P["dropped_in_air"], dropped <= P["dropped_in_air"])
    _check(c, "grip_force_max_n", rec.max_grip, P["grip_force_max_n"], rec.max_grip <= P["grip_force_max_n"] + 1e-9, "N")
    _touch_tilt(c, rec, P)
    _safety(c, rec, P)
    ok = all(ch["ok"] for ch in c.values())
    return {"test": "vln_fetch_dev", "pass": ok, "diag": {"replies": [h[2] for h in node.server.history]},
            "episodes": {"vln_fetch": {"status": "pass" if ok else "fail", "reason": "; ".join(h[2] for h in node.server.history),
                                       "checks": c, "modes": rec.modes(), "log": [], "_trace": rec.trace_csv()}}}


# ------------------------------------------------------------------ VLM held-out frames (render only, never a landing on a spot)
def run_vlm_frames(make_backend, T=None, seconds=None, extra_flags=None, out_dir=None):
    """mission_tests.yaml vlm_frames_heldout: take off at the start, fly over each spot at alt_m, hold until settled, save
    the SAME crop the landing check would send (crops/<spot>.png + frames.json), fly back, land at the start. No model is
    asked here (scripts/score_vlm_frames.py scores the crops offline). Pass = a crop for every spot (plumbing)."""
    import json as _json
    from dataclasses import dataclass as _dc
    from gurdy4_flight.vln_node import manager_world
    from gurdy4_modes.landing_witness import _camera, body_mask, crop_disc, png_bytes
    from gurdy4_modes.missions import FlyTo, Land, Step, Takeoff
    from gurdy4_modes.state import Result
    T = T or load_tests()
    V = T["vlm_frames_heldout"]
    gt = _json.loads((ROOT / "docs/data/lab4_air/lab4_air_gt.json").read_text())      # the MAP: no hazards in it
    cfg, flags, rcfg = load_all(**{"flight_enabled": True, **(extra_flags or {})})
    W = cfg["landing"]["vlm_witness"]
    world = manager_world(gt)
    r = make_backend(cfg, flags, rcfg, world, tuple(V["start"]))
    mm = ModeManager(r, world, cfg, flags, rcfg)
    offline = hasattr(r, "offline")
    mm.run(1.5) if offline else _settle(r, mm)
    rec = Recorder(mm, r)
    out = Path(out_dir) / "crops" if out_dir else None
    cam, saved = _camera(rcfg), {}

    @_dc
    class Snap(Step):
        spot: dict
        timeout_s: float = 8.0

        @property
        def name(self):
            return f"frame over {self.spot['name']}"

        def start(self, c):
            self.t0 = c.mm._t
            return Result(True)

        def done(self, c):
            if c.mm._t - self.t0 < 1.5:                                    # settle the hover first
                return False
            fr = c.mm.robot.landing_frame() if hasattr(c.mm.robot, "landing_frame") else None
            if fr is None or fr["now"] - fr["t"] > W["frame_max_age_s"]:
                return False
            crop, info = crop_disc(fr["rgb"], cam, fr["xyz"], fr["rpy"], (self.spot["x"], self.spot["y"]),
                                   W["crop_radius_m"], 0.0, body_mask(rcfg, fr.get("opening", 0.09)))
            rec_ = {"spot": self.spot["name"], "expect": self.spot["expect"], **{k: v for k, v in info.items()
                                                                                    if isinstance(v, (int, float, str))}}
            if crop is not None and out is not None:
                out.mkdir(parents=True, exist_ok=True)
                (out / f"{self.spot['name']}.png").write_bytes(png_bytes(crop))
                rec_["file"] = f"{self.spot['name']}.png"
            saved[self.spot["name"]] = rec_
            return True

    alt = float(V["alt_m"])
    steps = [WaitStable(), Takeoff(alt)]
    for sp in V["spots"]:
        steps += [FlyTo(sp["x"], sp["y"], alt), Snap(sp)]
    steps += [FlyTo(V["start"][0], V["start"][1], alt), Land(V["start"][0], V["start"][1])]
    m = drive(r, mm, Mission(Ctx(mm), steps), rec, seconds or 60.0 * len(V["spots"]))
    if out is not None:
        (Path(out_dir) / "frames.json").write_text(_json.dumps(saved, indent=1))
    c = {}
    n = sum(1 for v in saved.values() if v.get("file"))
    _check(c, "frames", n, V["pass"]["frames"], n >= V["pass"]["frames"])
    _safety(c, rec, {"tilt_max_deg": 20.0, "motors_off_in_air": 0, "illegal_transitions": 0, "touchdown_vz_max_mps": 0.3})
    ok = all(ch["ok"] for ch in c.values())
    return {"test": "vlm_frames_heldout", "pass": bool(ok), "diag": {"frames": saved},
            "episodes": {"frames": {"status": m.status, "reason": m.reason, "checks": c, "modes": rec.modes(), "log": m.log,
                                    "_trace": rec.trace_csv()}}}
