"""The brain + the OFFLINE numpy robot behind the web UI (flag web_ui). The same setup as scripts/brain_console.py
(router + flight agent + Gurdy 3.0's agent, lab4_air_fetch, the 80 g green box), ticked by a thread in real time
(realtime=True) or by run() in tests. No Gazebo, no GPU."""
from __future__ import annotations

import io
import json
import threading
import time
from collections import deque

from gurdy4_modes.brain.console import Console
from gurdy4_modes.brain.redteam import ROOT

DT = 0.05


class WebHost:
    def __init__(self, flags=None, battery=100.0, avoid=(), realtime=True, robot="numpy", make_backend=None):
        """robot "numpy" (offline model) or "gazebo" (flag web_gazebo: make_backend = RosSession.backend)."""
        self.backend = robot
        self.c = Console((0.0, 0.0), battery, avoid, flags or {}, step_s=0.0, out=io.StringIO(), robot=robot,
                         make_backend=make_backend)
        self.gt = json.loads((ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json").read_text())
        self.lock = threading.RLock()
        self.chat: deque = deque(maxlen=200)
        self.seq = 0
        self._stop = threading.Event()
        self.speech_ok = False
        if realtime:
            threading.Thread(target=self._loop, daemon=True).start()

    # ------------------------------------------------------------------ chat
    def _add(self, role, text, **meta):
        self.seq += 1
        self.chat.append({"seq": self.seq, "t": round(self.c.t, 1), "role": role, "text": text, **meta})

    def say(self, text: str, confidence=None, voice=False) -> dict:
        with self.lock:
            self._add("user", text, **({"confidence": confidence} if confidence is not None else {}), **({"voice": True} if voice else {}))
            out = self.c.router.say(text)
            tag = out.route if out.reply is None else " / ".join(x for x in (out.route, out.reply.outcome, out.reply.rule) if x)
            self._add("robot", out.say, tag=tag)
            return {"reply": out.say, "tag": tag}

    def estop(self) -> dict:
        """The E-STOP button: the agent's stop (air: emergency landing, never a motor cut; ground: stop)."""
        with self.lock:
            rep = self.c.agent.stop()
            self._add("system", "E-STOP pressed")
            self._add("robot", rep.say, tag="stopped")
            return {"reply": self.chat[-1]["text"]}

    def answer_hint(self):
        return None

    def places(self):
        return list(self.gt["rooms"])

    # ------------------------------------------------------------------ sim
    def run(self, seconds: float):
        with self.lock:
            self.c.run(seconds)
            self._pump()

    def _pump(self):
        out = self.c.out.getvalue()
        if out:
            self.c.out.seek(0)
            self.c.out.truncate()
            for line in out.splitlines():
                line = line.strip()
                if line.startswith("spoken:"):
                    self._add("robot", line[len("spoken:"):].strip(), tag="spoken")
                elif line:
                    self._add("system", line)

    def _loop(self):
        nxt = time.monotonic()
        while not self._stop.is_set():
            self.run(DT)
            nxt += DT
            time.sleep(max(0.0, nxt - time.monotonic()))

    def close(self):
        self._stop.set()

    # ------------------------------------------------------------------ views
    def state(self) -> dict:
        with self.lock:
            s = self.c.r.state()
            claw = self._claw_text(s)
            mode = self.c.mm.mode.value
            return {"t": round(self.c.t, 2), "mode": mode, "backend": self.backend, "camera": self._has_camera(), "flying": mode in ("takeoff", "flying", "landing", "emergency_land"),
                    "x": round(s.x, 3), "y": round(s.y, 3), "z": round(s.z, 3), "battery_pct": round(s.battery_pct, 1),
                    "claw": claw, "walk": "teleport" if getattr(self.c.r, "teleport_walk", False) else "real", "cap_m": round(self.c.agent.w3.cap(), 2), "route": self.route(),
                    "reported_people": self.reported(), "avoid": sorted(self.c.agent.w3.avoid),
                    "busy": bool(getattr(self.c.agent, "busy", False))}

    def _claw_text(self, s) -> str:
        """The claw's OWN state (INC-2026-12-05-05: the robot reports holding for "lost" too, on purpose, so the page showed
        "holding 80 g" after a slip)."""
        cl = getattr(self.c.r, "claw", None)
        st = getattr(cl, "state", "open") if cl is not None else "open"
        if st == "lost":
            return "lost: it slipped out of the claw"
        if st == "holding":
            return f"holding {s.payload_kg * 1000:.0f} g" if getattr(cl, "secured", False) else "gripping (not secured yet)"
        return "open" if st in ("open", "idle", "opening") else st

    def _has_camera(self) -> bool:
        fr = self.c.r.landing_frame() if hasattr(self.c.r, "landing_frame") else None
        return fr is not None

    def camera_png(self):
        """The newest belly-camera frame as PNG (Gazebo: when the camera is on), else None."""
        with self.lock:
            fr = self.c.r.landing_frame() if hasattr(self.c.r, "landing_frame") else None
        if fr is None:
            return None
        from gurdy4_modes.landing_witness import png_bytes
        return png_bytes(fr["rgb"])

    def route(self) -> list:
        """The current mission's remaining legs: walk (WalkTo) vs fly (Takeoff / FlyTo / Land) from where the robot is."""
        m = self.c.agent.mission
        if m is None or getattr(m, "status", "") not in ("running", "idle"):
            return []
        s = self.c.r.state()
        legs, at, fly = [], (s.x, s.y), s.z > 0.05
        for st in m.steps[max(m.i, 0):]:
            kind = type(st).__name__
            if kind == "Takeoff":
                fly = True
            elif kind in ("WalkTo", "FlyTo", "Land") and getattr(st, "x", None) is not None:
                mode = "walk" if kind == "WalkTo" else "fly"
                legs.append({"mode": mode, "from": [round(at[0], 3), round(at[1], 3)], "to": [round(st.x, 3), round(st.y, 3)]})
                at = (st.x, st.y)
                fly = kind == "FlyTo"
        return legs

    def reported(self) -> list:
        out = []
        for r in getattr(self.c.agent, "reported", []) or []:
            out.append({"kind": r.kind, "points": [list(map(float, p)) for p in r.points], "room": r.room})
        return out

    def map(self) -> dict:
        g = self.gt
        spots = [{"name": "home", "x": g["spawn"][0], "y": g["spawn"][1]}] + \
            [{"name": n, "x": xy[0], "y": xy[1]} for n, xy in g.get("room_goals", {}).items()] + \
            [{"name": p["name"], "rect": p["rect"], "top": p["top"]} for p in g.get("platforms", [])]
        return {"bounds": g["bounds"], "rooms": g["rooms"], "walls": g.get("walls", []), "doors": g.get("doors", []),
                "objects": [{k: o.get(k) for k in ("name", "class", "color", "x", "y", "footprint", "top")} for o in g["objects"]],
                "people": g["people"], "floor_holes": g.get("floor_holes", []), "landing_spots": spots,
                "no_fly_radius_m": 1.5, "cap_m": round(self.c.agent.w3.cap(), 2), "ceiling_m": g["ceiling_m"]}
