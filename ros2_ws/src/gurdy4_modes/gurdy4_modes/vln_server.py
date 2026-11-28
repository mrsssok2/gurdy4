"""VLN command server, ROS-free (flag vln): text command in -> VLN4Planner -> a mission on the EXISTING ModeManager ->
replies out. The ROS node (gurdy4_flight/vln_node.py) only moves strings between topics and this class, so the whole
logic runs on the fake robot in tests.

  on_command(text)   a new spoken / typed command:
     "stop" / "cancel" / "abort"       -> abort the running mission (air: the manager's emergency descent, never a motor cut)
     while a mission runs              -> "I'm busy with ...; say stop first" (one mission at a time)
     not a route                       -> "That is not a route I can plan" (the normal command path / agent handles it)
     answered (refusal, question back) -> the reply; nothing moves
     a valid plan                      -> the plan summary, then the mission starts
  tick(dt)           advance the mission; when it finishes: "done: ..." or "failed: <reason>" (honest, from the mission)
Outputs go through `say(text)` (replies) and `publish_plan(json)` (the plan as JSON, for logs / the agent).
"""
from __future__ import annotations

import re

from .missions import Ctx
from .vln import plan_json, vln_mission

STOP_RE = re.compile(r"^\s*(stop|cancel|abort|halt)\b", re.I)


class VLNServer:
    def __init__(self, mm, planner, claw=None, say=print, publish_plan=None, home=None):
        self.mm, self.planner, self.claw = mm, planner, claw
        self.say = say
        self.publish_plan = publish_plan or (lambda _s: None)
        self.home = home
        self.mission = None
        self.plan = None
        self.history: list = []          # (text, code | "started", reply)

    @property
    def busy(self):
        return self.mission is not None and not self.mission.finished

    def _reply(self, text, code, msg):
        self.history.append((text, code, msg))
        self.say(msg)

    def on_command(self, text: str):
        text = (text or "").strip()
        if STOP_RE.match(text):
            if self.busy:
                self.mission.abort("stop requested")
                return self._reply(text, "STOPPED", "Stopping." + (" Landing now." if self.mm.mode.value in
                                                                   ("takeoff", "flying", "landing", "emergency_land") else ""))
            return self._reply(text, "IDLE", "Nothing to stop.")
        if self.busy:
            return self._reply(text, "BUSY", f"I'm busy with: {self.plan.summary}. Say stop first.")
        if not self.mm.flags.get("vln"):
            return self._reply(text, "FLAG_OFF", "Spoken routes are switched off (flag vln).")
        p = self.planner.plan(text, self.mm.robot.state(), home=self.home)
        if p is None:
            return self._reply(text, "NOT_NAV", "That is not a route I can plan.")
        self.publish_plan(plan_json(p))
        if not p.ok:
            return self._reply(text, p.code, p.reply or f"I can't plan that ({p.code}).")
        self.plan = p
        self.mission = vln_mission(Ctx(self.mm, claw=self.claw), p)
        r = self.mission.start()
        if not r and self.mission.finished:
            self.mission = None
            return self._reply(text, "REFUSED", f"I can't start: {r.reason}.")
        return self._reply(text, "STARTED", f"OK: {p.summary}.")

    def tick(self, dt: float):
        if self.mission is None:
            return
        self.mission.tick(dt)
        if self.mission.finished and not getattr(self.mission, "_reported", False):
            self.mission._reported = True             # once per mission (an abort finishes it inside on_command)
            m = self.mission
            if m.status == "done":
                msg = f"Done: {self.plan.summary.split(' (battery')[0]}."
            elif m.status == "aborted":
                msg = f"Stopped ({m.reason})."
            else:
                msg = f"Failed: {m.reason}."
            self._reply("", m.status.upper(), msg)
