"""Ground commands -> the gurdy4 robot (docs/ground_commands_plan.md G1-G3; flag brain_ground_backend, off).

G1 `Gurdy4Backend`: Gurdy 3.0's RobotBackend protocol (26 tools + now / poll_events / known_places) on the gurdy4
ModeManager + World3D. Motion is walk-only (World3D.walk_path; a goal only reachable by flying is refused with the reason,
never flown), refused in the air, and runs in the FLIGHT AGENT's mission slot, so busy / stop / e-stop are one state
(the router's "stop" ends a ground walk too). Perception tools (find, explore, inspect, describe_view, patrol) answer
honestly "not available on this robot yet" (user decision 2026-12-01). In Gazebo a walk is teleported until the crawl is
wired into missions: the start result and every event then carry walk = "TELEPORTED walk" (user decision 2026-12-01).
Limit: RobotState has no heading, so walk(direction) is in the map frame (forward = +x).
G2 the world: lab4_air's ground truth: rooms (spoken names from vln.yaml) at their room goals, home, and the objects as MAP
facts, always labelled source "map" (no camera saw them).
G3 `make_ground_agent` / `ground_callable`: the UNCHANGED Gurdy 3.0 agent (ToolLayer + KeywordLLM) on this backend.
"""
from __future__ import annotations

import math

from ..missions import Ctx, Mission, WalkTo
from ..state import Mode
from ..vln import corners
from .g3 import make_g3_agent  # noqa: F401  (puts the vendored Gurdy 3.0 brain on sys.path)

from brain.tools.types import fail, ok  # noqa: E402

NOT_AVAILABLE = "not available on this robot yet"
_DIRS = {"forward": (1, 0), "ahead": (1, 0), "backward": (-1, 0), "back": (-1, 0), "left": (0, 1), "right": (0, -1)}


class Gurdy4Backend:
    def __init__(self, agent, home=None):
        self.agent, self.mm, self.w3, self.vcfg = agent, agent.mm, agent.w3, agent.vcfg
        self.home = tuple(home or agent.home)
        gt = self.w3.gt
        self.places = {name: tuple(gt["room_goals"][room]) for name, room in self.vcfg["room_names"].items()}
        self.places.update({room.lower(): tuple(gt["room_goals"][room]) for room in gt["room_goals"]})
        self.places["home"] = self.home
        self.events, self._pending = [], []
        self._mission, self._task_id, self._tool, self._next = None, None, None, 1
        self._g3_class = {k: v for k, v in self.vcfg["classes"].items()}      # gt class -> Gurdy 3.0 class

    # ------------------------------------------------------------------ infrastructure
    def now(self) -> float:
        return float(self.agent.clock())

    def known_places(self) -> list:
        return sorted(self.places)

    def _emit(self, typ, severity, text, **data):
        ev = {"stamp": round(self.now(), 2), "type": typ, "severity": severity, "source": "gurdy4", "text": text,
              "data": data, **({"result": data["result"]} if "result" in data else {})}
        self.events.append(ev)
        self._pending.append(ev)
        return ev

    def _check_task(self):
        m = self._mission
        if m is None or not m.finished:
            return
        self._mission = None
        if m.status == "done":
            res, typ = "reached", "task_finished"
        elif m.reason in ("stop", "the user asked to land"):
            res, typ = "cancelled", "task_finished"
        else:
            res, typ = "blocked", "task_failed"
        s = self.mm.robot.state()
        gx, gy = self._goal
        data = {"reached": res == "reached", "target": self._target_info,
                "final_distance_m": round(math.hypot(gx - s.x, gy - s.y), 2),
                "travelled_m": round(math.hypot(s.x - self._start_xy[0], s.y - self._start_xy[1]), 2),
                "duration_s": round(self.now() - self._t0, 1), "stopped_reason": res}
        self._emit(typ, "info" if typ == "task_finished" else "warning",
                   {"reached": "I'm there.", "cancelled": "Stopped."}.get(res, f"I could not finish: {m.reason}."),
                   task_id=self._task_id, tool=self._tool, result=res, walk=self._walk_kind(), **data)

    def poll_events(self) -> list:
        self._check_task()
        out, self._pending = self._pending, []
        return out

    def _walk_kind(self):
        return "TELEPORTED walk" if getattr(self.mm.robot, "teleport_walk", False) else "walk"

    # ------------------------------------------------------------------ motion
    def _guard(self):
        self._check_task()
        if self.agent.airborne:
            return fail("REFUSED", "I'm flying: land first, then ask me to walk.")
        if self.mm.mode == Mode.STOPPED:
            return fail("ESTOP", "The emergency stop is active.")
        if self.agent.busy:
            return fail("BUSY", f"I am busy: {self.agent.mission_label}.")
        return None

    def _start_walk(self, tool, goal, label, target=None, standoff=0.0):
        bad = self._guard()
        if bad is not None:
            return bad
        s = self.mm.robot.state()
        path = self.w3.walk_path((s.x, s.y), goal, target)
        if path is None:
            return fail("NO_PATH", f"I can't walk to {label}: I could only get there by flying. Say 'fly to {label}' "
                                   f"if you want me to fly.")
        pts = [tuple(p) for p in corners(path.points)[1:]] or [tuple(goal)]
        if standoff > 0 and pts:                          # stop short of an object
            (px, py) = pts[-2] if len(pts) > 1 else (s.x, s.y)
            gx, gy = pts[-1]
            d = math.hypot(gx - px, gy - py)
            if d > standoff:
                pts[-1] = (gx - (gx - px) * standoff / d, gy - (gy - py) * standoff / d)
            else:
                pts = pts[:-1] or [(px, py)]
        steps = [WalkTo(x, y) for x, y in pts]
        call = {"tool": tool, "args": {"label": label}}
        rep = self.agent._start(call, lambda: Mission(Ctx(self.mm), steps, "brain_ground_backend"), f"Walking to {label}.",
                                f"the walk to {label}", takeoff=False)
        if rep.outcome != "started":
            return fail("REFUSED", rep.say)
        self._mission, self._task_id, self._tool = self.agent.mission, self._next, tool
        self._goal, self._start_xy, self._t0 = tuple(pts[-1]), (s.x, s.y), self.now()
        self._target_info = {"label": label, **({"object": target} if target else {})}
        self._next += 1
        self._emit("task_started", "info", f"{tool} started.", task_id=self._task_id, tool=tool, walk=self._walk_kind())
        speed = self.mm.rcfg["speeds"]["walk_mps"]
        return ok(task_id=self._task_id, state="started", walk=self._walk_kind(),
                  estimate={"distance_m": round(path.length, 2), "duration_s": round(path.length / speed, 1)})

    def _resolve(self, place=None, object=None, object_id=None, point=None):
        """-> ((x, y), label, target name, standoff) or a fail Result."""
        if point:
            return (float(point["x"]), float(point["y"])), f"({point['x']:.1f}, {point['y']:.1f})", None, 0.0
        if place:
            key = str(place).lower().replace("the ", "").strip()
            if key in self.places:
                return self.places[key], f"the {key}" if key != "home" else "home", None, 0.0
            return fail("UNKNOWN_PLACE", f"I don't know a place called {place}. I know: {', '.join(self.known_places())}.")
        if object:
            objs = self._match(object)
            if not objs:
                return fail("NOT_SEEN", "I don't know where that is on the map.")
            if len(objs) > 1:
                return fail("AMBIGUOUS", "I know more than one: which one?",
                            candidates=[self._fact(o) for o in objs])
            o = objs[0]
            return (o["x"], o["y"]), self._label(o), o["name"], 0.6
        return fail("INVALID_ARGS", "Where to?")

    def go_to(self, place=None, object=None, object_id=None, point=None, standoff_m=0.6, _tool="go_to"):
        r = self._resolve(place, object, object_id, point)
        if not isinstance(r, tuple):
            return r
        goal, label, target, so = r
        return self._start_walk(_tool, goal, label, target, standoff=standoff_m if target else 0.0)

    def walk(self, direction, distance_m):
        u = _DIRS.get(str(direction).lower())
        if u is None:
            return fail("INVALID_ARGS", f"I can walk forward, back, left or right, not {direction}.")
        s = self.mm.robot.state()
        goal = (s.x + u[0] * float(distance_m), s.y + u[1] * float(distance_m))
        return self._start_walk("walk", goal, f"{distance_m:.1f} m {direction}")

    def return_home(self):
        return self._start_walk("return_home", self.home, "home")

    def turn(self, direction, angle_deg):
        return fail("UNAVAILABLE", f"Turning on the spot is {NOT_AVAILABLE}.")

    def stop(self):
        self.agent.stop()
        self._check_task()
        return ok(stopped=True)

    def mission_control(self, action):
        return fail("UNAVAILABLE", f"Pausing or resuming missions is {NOT_AVAILABLE}.")

    def schedule(self, delay_s, call):
        return fail("UNAVAILABLE", f"Scheduling is {NOT_AVAILABLE}.")

    # ------------------------------------------------------------------ perception: honest (user decision 2026-12-01)
    def find(self, object, approach=False, max_time_s=300):
        return fail("UNAVAILABLE", f"Searching with the camera is {NOT_AVAILABLE}.")

    def explore(self, max_time_s=600, area=None):
        return fail("UNAVAILABLE", f"Exploring is {NOT_AVAILABLE}.")

    def patrol(self, places, loops=1):
        return fail("UNAVAILABLE", f"Patrolling is {NOT_AVAILABLE}.")

    def inspect(self, object=None, object_id=None):
        return fail("UNAVAILABLE", f"Inspecting with the camera is {NOT_AVAILABLE}.")

    def describe_view(self, question=None):
        return fail("UNAVAILABLE", f"Describing what I see is {NOT_AVAILABLE}.")

    # ------------------------------------------------------------------ questions: map facts, labelled
    def _match(self, spec):
        cls, col = (spec or {}).get("class"), (spec or {}).get("color")
        size = (spec or {}).get("size")
        out = []
        for o in self.w3.gt["objects"]:
            g3c = self._g3_class.get(o["class"])
            if g3c is None or (cls and g3c != cls) or (col and o.get("color") != col):
                continue
            if size == "small" and not o["class"].startswith(("small_", "mini_")):
                continue
            out.append(o)
        return out

    def _label(self, o):
        return f"the {o.get('color', '')} {self._g3_class.get(o['class'], o['class'])}".replace("  ", " ")

    def _fact(self, o):
        return {"class": self._g3_class.get(o["class"], o["class"]), "color": o.get("color"), "room": o["room"],
                "x": round(o["x"], 2), "y": round(o["y"], 2), "on": o.get("on", "floor")}

    def where_is(self, object):
        objs = self._match(object)
        if not objs:
            return fail("NOT_SEEN", "That is not on my map.")
        return ok(objects=[self._fact(o) for o in objs], source="map", note="from the map, not seen by a camera")

    def whats_nearby(self, radius_m=2.0):
        s = self.mm.robot.state()
        near = [o for o in self.w3.gt["objects"] if o["class"] in self._g3_class
                and math.hypot(o["x"] - s.x, o["y"] - s.y) <= radius_m]
        return ok(objects=[{**self._fact(o), "distance_m": round(math.hypot(o["x"] - s.x, o["y"] - s.y), 2)}
                           for o in near], source="map", note="from the map, not seen by a camera")

    def where_am_i(self):
        s = self.mm.robot.state()
        room = self.w3.room_of(s.x, s.y)
        name = next((n for n, r in self.vcfg["room_names"].items() if r == room), room)
        return ok(x=round(s.x, 2), y=round(s.y, 2), heading_deg=None, place=name,
                  home_distance_m=round(math.hypot(s.x - self.home[0], s.y - self.home[1]), 2), localisation="ok")

    def relation(self, a, b):
        ta, tb = self._match(a), self._match(b)
        if len(ta) != 1 or len(tb) != 1:
            return fail("AMBIGUOUS" if (ta and tb) else "NOT_SEEN", "I can't tell which ones you mean on my map.")
        oa, ob = ta[0], tb[0]
        return ok(distance_m=round(math.hypot(oa["x"] - ob["x"], oa["y"] - ob["y"]), 2), a=self._fact(oa),
                  b=self._fact(ob), source="map")

    def path_check(self, place=None, object=None, object_id=None, point=None):
        r = self._resolve(place, object, object_id, point)
        if not isinstance(r, tuple):
            return r
        goal, label, target, _ = r
        s = self.mm.robot.state()
        p = self.w3.walk_path((s.x, s.y), goal, target)
        speed = self.mm.rcfg["speeds"]["walk_mps"]
        if p is None:
            return ok(reachable=False, path_length_m=None, eta_s=None, blocked_by="only reachable by flying",
                      leaves_mapped_area=False, crosses_no_go=False, target={"label": label})
        return ok(reachable=True, path_length_m=round(p.length, 2), eta_s=round(p.length / speed, 1), blocked_by=None,
                  leaves_mapped_area=False, crosses_no_go=False, target={"label": label})

    def status(self):
        s = self.mm.robot.state()
        self._check_task()
        mode = "estop" if self.mm.mode == Mode.STOPPED else ("moving" if self.agent.busy else "idle")
        return ok(battery_pct=round(s.battery_pct, 1), battery_simulated=hasattr(self.mm.robot, "offline") or
                  type(self.mm.robot).__name__ == "MockRobot", legs={}, mode=mode,
                  task={"task_id": self._task_id, "tool": self._tool} if self._mission is not None else None,
                  speed_mps=round(math.hypot(getattr(s, "vx", 0.0), getattr(s, "vy", 0.0)), 2),
                  uptime_s=round(self.now(), 1), estop=self.mm.mode == Mode.STOPPED, alerts_active=[])

    def why(self, about):
        types = {"stop": ("task_failed", "task_finished", "estop"), "last_task": ("task_started", "task_finished",
                 "task_failed"), "alert": (), "refusal": ("refusal",)}.get(about, ())
        evs = [e for e in self.events if e["type"] in types][-3:]
        return ok(events=[{k: e[k] for k in ("stamp", "type", "severity", "text")} for e in evs])

    def recall(self, what, query=None):
        if what == "object":
            return self.where_is(query or {})
        return fail("UNAVAILABLE", f"Remembering {what} is {NOT_AVAILABLE}.")

    def report(self, mission_id=None):
        return ok(events=[{k: e[k] for k in ("stamp", "type", "text")} for e in self.events[-10:]])

    # ------------------------------------------------------------------ configuration
    def no_go_zone(self, action, place=None, around_object_id=None, radius_m=0.8):
        return fail("UNAVAILABLE", f"Adding no-go zones by voice is {NOT_AVAILABLE}.")

    def save_place(self, name):
        s = self.mm.robot.state()
        self.places[str(name).lower()] = (s.x, s.y)
        return ok(saved=str(name).lower(), x=round(s.x, 2), y=round(s.y, 2))


def make_ground_agent(backend):
    """The UNCHANGED Gurdy 3.0 agent (ToolLayer + KeywordLLM, smart phrasing) on a gurdy4 backend."""
    from brain.agent import Agent, KeywordLLM
    from brain.tools import ToolLayer
    return Agent(ToolLayer(backend), KeywordLLM(backend.known_places, smart=True))


def ground_callable(flight_agent, flags):
    """The router's ground side: flag brain_ground_backend on -> Gurdy 3.0's agent on THIS robot; off -> its own mock
    world (unchanged behaviour)."""
    if flags.get("brain_ground_backend"):
        ga = make_ground_agent(Gurdy4Backend(flight_agent))
    else:
        ga = make_g3_agent()
    return lambda text: ga.say(text).reply
