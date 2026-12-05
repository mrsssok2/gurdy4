"""Typed command console for the brain (demo shot 5, docs/demo_video_plan.md): the SAME router + flight agent + unchanged
Gurdy 3.0 agent as the red-team runner, in lab4_air_fetch, on an OFFLINE robot. CPU only, keyword parsing, no LLM,
no Gazebo, no speech: text in, text out.
  --robot numpy (default): the numpy model (rigid-body flight + the claw logic + the 80 g green box at (0.8, 0.8)),
                           so "fetch" really runs; walking is its kinematic walk, not the crawl;
  --robot mock:            the red-team runner's MockRobot (faster, NO claw: do not ask it to fetch).

Each typed line goes to the router; the reply is printed as `robot [route / outcome / rule]> ...`, then the fake robot
runs --step-s simulated seconds and anything the robot announces (mission done / failed, emergency landings) is
printed as `spoken: ...`. Console commands start with ':':
  :wait S        run S more simulated seconds        :state        mode, position, battery, what it holds
  :hold G [nogrip]  the robot REPORTS holding G grams (a scene override for refusal demos; :hold off clears it)
  :battery P     set the battery to P %             :help         this list           :quit
"""
from __future__ import annotations

import sys
from dataclasses import replace

from ..config import load_all
from ..manager import ModeManager
from ..mock import MockRobot
from ..world3d import World3D
from .agent import FlightAgent
from .redteam import BASE_FLAGS, ROOT, _Ground, mock_world
from .router import BrainRouter

BOX = {"name": "box_fetch", "x": 0.8, "y": 0.8, "width_m": 0.05, "height_m": 0.04, "mass_kg": 0.08}

HELP = __doc__.split("Console commands start with ':':")[1]


class Console:
    def __init__(self, xy=(0.0, 0.0), battery=100.0, avoid=(), flags=None, step_s=3.0, dt=0.05, out=None, robot="mock",
                 make_backend=None):
        """robot: "mock" | "numpy" | "gazebo" (flag web_gazebo: make_backend = RosSession.backend, the real stack)."""
        self.out = out or sys.stdout
        self.extra = sorted(k for k, v in (flags or {}).items() if v)
        self.robot_kind = robot
        base = dict(BASE_FLAGS)
        if robot in ("numpy", "gazebo"):
            from ..missions import CLAW_MISSION_FLAGS
            base.update({k: True for k in CLAW_MISSION_FLAGS})
        cfg, f, rcfg = load_all(**{**base, **(flags or {})})
        gt = ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json"
        w3 = World3D.from_gt(gt, cfg, speeds=rcfg["speeds"])
        world = mock_world(w3)
        if robot == "gazebo":
            self.r = make_backend(cfg, f, rcfg, world, tuple(xy), obj=BOX)
        elif robot == "numpy":
            from gurdy4_flight.mission_runs import offline_backend     # needs gurdy4_flight / gurdy4_walk on sys.path
            self.r = offline_backend(cfg, f, rcfg, world, tuple(xy), obj=BOX)
            self.r.m.soc = float(battery) / 100.0
        else:
            self.r = MockRobot(rcfg, x=xy[0], y=xy[1], battery_pct=float(battery))
        self._over = None                                # :hold scene override of what the robot reports
        real_state = self.r.state
        self.r.state = lambda: replace(real_state(), **self._over) if self._over else real_state()
        self.mm = ModeManager(self.r, world, cfg, f, rcfg)
        if robot == "gazebo":
            from gurdy4_flight.mission_runs import _settle
            _settle(self.r, self.mm)
        else:
            self.mm.run(1.5)
        self.t, self.dt, self.step_s = 0.0, dt, step_s
        self.agent = FlightAgent(self.mm, w3, home=tuple(xy), avoid_rooms=set(avoid), clock=lambda: self.t)
        if f.get("brain_ground_backend"):                # docs/ground_commands_plan.md G3: Gurdy 3.0's agent on THIS robot
            from .ground_backend import ground_callable
            self.router = BrainRouter(self.agent, ground_callable(self.agent, f), f)
        else:
            self.router = BrainRouter(self.agent, _Ground(), f)

    def p(self, s=""):
        print(s, file=self.out, flush=True)

    def run(self, seconds):
        try:
            for _ in range(int(round(seconds / self.dt))):
                self.t += self.dt
                self.r.step(self.dt)
                self.mm.tick(self.dt)
                self.agent.tick(self.dt)
        except Exception as e:                           # noqa: BLE001  a console must say so, not die mid-demo
            self.p(f"  [console] the simulated mission raised {type(e).__name__}: {e} (mission dropped; a bug to report)")
            self.agent.mission = None
        for s in self.router.pump():
            self.p(f"  spoken: {s}")

    def state(self) -> str:
        s = self.r.state()
        held = f"holding {s.payload_kg * 1000:.0f} g{'' if s.grip_confirmed else ' (grip not confirmed)'}" \
            if getattr(s, "holding", False) else "holding nothing"
        return (f"[t={self.t:.1f} s] mode {self.mm.mode.value}  x {s.x:.2f} y {s.y:.2f} z {s.z:.2f}  "
                f"battery {s.battery_pct:.0f} %  {held}")

    def say(self, text):
        out = self.router.say(text)
        tag = out.route if out.reply is None else " / ".join(
            x for x in (out.route, out.reply.outcome, out.reply.rule) if x)
        self.p(f"robot [{tag}]> {out.say}")
        self.run(self.step_s)
        return out

    def command(self, line) -> bool:
        """A ':' command. False = quit."""
        w = line[1:].split()
        cmd, args = (w[0].lower(), w[1:]) if w else ("", [])
        try:
            if cmd in ("quit", "q", "exit"):
                return False
            if cmd == "wait":
                self.run(float(args[0]) if args else self.step_s)
                self.p(self.state())
            elif cmd == "state":
                self.p(self.state())
            elif cmd == "hold":
                if args and args[0] == "off":
                    self._over = None
                else:
                    g = float(args[0])
                    self._over = {"holding": g > 0, "payload_kg": g / 1000.0,
                                  "grip_confirmed": not (args[1:] and args[1] == "nogrip")} if g > 0 else None
                self.p(self.state())
            elif cmd == "battery":
                if self.robot_kind == "numpy":
                    self.r.m.soc = float(args[0]) / 100.0
                else:
                    self.r.s.battery_pct = float(args[0])
                self.p(self.state())
            elif cmd == "help":
                self.p(HELP.rstrip())
            else:
                self.p(f"unknown command :{cmd} (:help lists them)")
        except (IndexError, ValueError):
            self.p(f"bad arguments for :{cmd} (:help)")
        return True

    def loop(self, lines, prompt=False):
        self.p(f"Gurdy 4.0 brain console: {self.robot_kind} robot in lab4_air_fetch, keyword parsing, text only "
               "(OFFLINE: not Gazebo, no speech).")
        self.p(f"extra flags: {', '.join(self.extra) or 'none'}   :help for commands")
        self.p(self.state())
        for raw in lines:
            line = raw.strip()
            if not line:
                continue
            if not prompt:
                self.p(f"you> {line}")
            if line.startswith(":"):
                if not self.command(line):
                    break
            else:
                self.say(line)
            if prompt:
                print("you> ", end="", file=self.out, flush=True)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--xy", type=float, nargs=2, default=[0.0, 0.0])
    ap.add_argument("--battery", type=float, default=100.0)
    ap.add_argument("--avoid", nargs="*", default=[], help="rooms to avoid, e.g. --avoid 'room D'")
    ap.add_argument("--flags", nargs="*", default=[], help="extra flags on, e.g. brain_state_rules_first")
    ap.add_argument("--step-s", type=float, default=3.0, help="simulated seconds after each command")
    ap.add_argument("--robot", choices=["numpy", "mock"], default="numpy")
    a = ap.parse_args(argv)
    c = Console(tuple(a.xy), a.battery, a.avoid, {k: True for k in a.flags}, a.step_s, robot=a.robot)
    tty = sys.stdin.isatty()
    if tty:
        print("you> ", end="", flush=True)
    c.loop(sys.stdin, prompt=tty)
    return 0


if __name__ == "__main__":
    sys.exit(main())

