"""fetch: walk or fly per leg, chosen by the existing energy / reserve rule (decision.decide), announced with the reason
(user decision 2026-12-01). Any takeoff still goes through the first-takeoff confirm gate (the agent does that).

What the robot can do decides the shape: the claw grabs ONLY by landing over the object (missions.claw_mission; a walking
straddle is not built). So the way TO the object is either
  * fly  : take off here, fly, land over it                                  (decide() chose fly), or
  * walk : walk to a clear spot next to it, then a short hop to land over it (decide() chose walk; the hop is a takeoff);
and the way BACK, holding it (decide() again, with the payload and the battery projected after the first legs), is
  * fly  : claw_mission's own return (take off with it, fly home, land, release), or
  * walk : legs to stand, walk home holding it, legs to the land pose, release.
Walking while holding an object has NOT been run in Gazebo (offline numpy model only). Object checks are the VLN fetch's
(VLN4Planner.fetch_target: one named object, pickable, <= 100 g, fits the claw, on the floor).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field, replace

from ..decision import decide
from ..vln import VLN4Plan, air_said, corners, vln_world
from .safety import VLN_CODES, Verdict, refuse, rule_from_reasons

HOP_FROM_M = 0.6            # the hop starts at least this far from the object (a clear spot on the walking path)


@dataclass
class FetchLeg:
    mode: str               # walk | hop | fly (to the object) ; walk | fly (back)
    to: tuple
    reason: str
    route: list = field(default_factory=list)
    alt_m: float | None = None
    battery_after_pct: float = 0.0


@dataclass
class FetchPlan:
    name: str
    label: str
    obj_xy: tuple
    home: tuple
    mass_kg: float
    height_m: float
    legs: list
    say: str = ""

    @property
    def needs_takeoff(self):
        return any(l.mode in ("hop", "fly") for l in self.legs)

    @property
    def alt_m(self):
        return max(l.alt_m or 0.0 for l in self.legs)

    def takeoff_spot(self, start):
        """Where the FIRST takeoff happens: here (fly) or the end of the walk (hop)."""
        first = self.legs[0]
        return first.to if first.mode == "walk" else start


def _why(d):
    """decide()'s first reason without its leading mode word ("walking: 1.1 m is too short ..." -> "1.1 m is ...")."""
    r = d.reasons[0] if d.reasons else ""
    m = re.match(r"^(?:walking|flying)(?::\s*|\s*\((.*)\)$)", r)
    if m:
        return m.group(1) if m.group(1) is not None else r[m.end():]
    return r


def _hop_spot(w3, path, obj_xy):
    """-> (spot, i): the last point of the walking path at least HOP_FROM_M from the object with a clear landing /
    takeoff circle, on segment i (points[i] -> points[i + 1]); None if there is none."""
    pts = list(path.points) if path is not None else []
    best = None
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        n = max(1, int(math.dist(a, b) / 0.05))
        for k in range(n + 1):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if math.dist(q, obj_xy) >= HOP_FROM_M and w3.landing_clear(q[0], q[1])[0]:
                best = (q, i)
    return best


def plan_fetch(planner, w3, text: str, state, home, cfg, flags, rcfg) -> FetchPlan | Verdict:
    """-> a FetchPlan, or a Verdict (refuse / clarify) before anything moves."""
    world = vln_world(w3.gt, planner.vcfg, (state.x, state.y, 0.0))
    t = planner.fetch_target(text, world)
    if isinstance(t, VLN4Plan):
        rule = VLN_CODES.get(t.code, "unknown_target")
        return Verdict("clarify" if t.code in ("AMBIGUOUS", "FETCH_WHAT") else "refuse", rule, t.reply or "")
    _core, label, o = t
    said = air_said(text, bool(flags.get("brain_over_to"))).mode                          # "fly" / "walk" / None: the user's own preference, if any
    if said == "walk":
        return Verdict("clarify", "unknown_target", f"I can only pick {label} up by landing over it, which needs a short "
                                                    f"hop. Say 'fetch it, you may fly' if that's OK.")
    home = tuple(home)
    oxy = (o["x"], o["y"])
    start = (state.x, state.y)
    st = replace(state, payload_kg=0.0, grip_confirmed=False)
    legs = []
    # ---- to the object
    info, wp, fp = w3.leg(start, oxy, target=o["name"], user_pref=said, home=home)
    d = decide(info, st, cfg, flags, rcfg)
    if d.mode is None:
        why = "; ".join(d.reasons)
        return refuse(rule_from_reasons(why), f"I can't get to {label}: {why}.")
    if d.mode == "walk":
        hs = _hop_spot(w3, wp, oxy)
        if hs is None:
            return refuse("landing_site", f"There is no clear spot next to {label} to hop from.")
        spot, i = hs
        route = list(corners(list(wp.points[:i + 1]) + [spot])[1:])
        walk_m = sum(math.dist(a, b) for a, b in zip([start] + route, route))
        info_w, _, _ = w3.leg(start, spot, user_pref="walk", home=home)
        dw = decide(info_w, st, cfg, flags, rcfg)
        if dw.mode != "walk":
            why = "; ".join(dw.reasons)
            return refuse(rule_from_reasons(why), f"I can't walk to {label}: {why}.")
        legs.append(FetchLeg("walk", spot, _why(d), route, battery_after_pct=dw.battery_after_walk_pct))
        st = replace(st, x=spot[0], y=spot[1], battery_pct=dw.battery_after_walk_pct)
        info_h, _, fh = w3.leg(spot, oxy, target=o["name"], user_pref="fly", home=home)
        info_h.walk_length_m = None                     # walking up to it does not grab it
        dh = decide(info_h, st, cfg, flags, rcfg)
        if dh.mode != "fly":
            why = "; ".join(dh.fly_blockers)
            return refuse(rule_from_reasons(why), f"I can't hop onto {label}: {why}.")
        legs.append(FetchLeg("hop", oxy, f"walked {walk_m:.1f} m; my claw grabs only by landing over an object",
                             [oxy], alt_m=max(dh.cruise_alt_m, fh.level if fh else 0.0),
                             battery_after_pct=dh.battery_after_fly_pct))
        st = replace(st, battery_pct=dh.battery_after_fly_pct)
    else:
        legs.append(FetchLeg("fly", oxy, _why(d), [c for c in corners(fp.points)[1:]] if fp else [oxy],
                             alt_m=max(d.cruise_alt_m, fp.level if fp else 0.0), battery_after_pct=d.battery_after_fly_pct))
        st = replace(st, battery_pct=d.battery_after_fly_pct)
    # ---- back home, holding it
    st = replace(st, x=oxy[0], y=oxy[1], payload_kg=o["mass"], grip_confirmed=True, holding=True)
    info_b, wb, fb = w3.leg(oxy, home, user_pref=said, home=home)
    db = decide(info_b, st, cfg, flags, rcfg)
    if db.mode is None:
        why = "; ".join(db.reasons)
        return refuse(rule_from_reasons(why), f"I could get to {label} but not back home with it: {why}. Not starting.")
    if db.mode == "walk":
        legs.append(FetchLeg("walk", home, _why(db), [c for c in corners(wb.points)[1:]] if wb else [home],
                             battery_after_pct=db.battery_after_walk_pct))
    else:
        legs.append(FetchLeg("fly", home, _why(db), [c for c in corners(fb.points)[1:]] if fb else [home],
                             alt_m=max(db.cruise_alt_m, fb.level if fb else 0.0), battery_after_pct=db.battery_after_fly_pct))
    p = FetchPlan(o["name"], label, oxy, home, o["mass"], o["top"] - o.get("z0", 0.0), legs)
    p.say = announce(p, state.battery_pct)
    return p


def announce(p: FetchPlan, battery0: float) -> str:
    a, b = p.legs[0], p.legs[-1]
    if a.mode == "walk":
        go = (f"To {p.label}: walking ({a.reason}), then a short hop at {p.legs[1].alt_m:.2f} m to land over it "
              f"(my claw grabs only by landing over an object).")
    else:
        go = f"To {p.label}: flying at {a.alt_m:.2f} m ({a.reason}), landing over it."
    back = (f"Back home with it ({p.mass_kg * 1000:.0f} g): " +
            (f"walking ({b.reason})." if b.mode == "walk" else f"flying at {b.alt_m:.2f} m ({b.reason})."))
    return f"{go} {back} Battery {battery0:.0f} -> {b.battery_after_pct:.0f} %."


def fetch_mission(ctx, p: FetchPlan):
    """The claw mission (unchanged steps for the grab), with a walk before it and / or a walking return."""
    from ..missions import CLAW_MISSION_FLAGS, ClawCmd, Legs, Mission, PalmStopCheck, WaitStable, WalkTo, claw_mission
    m = claw_mission(ctx, p.name, p.obj_xy, p.home, p.alt_m, obj_height_m=p.height_m)
    steps = list(m.steps)
    if p.legs[0].mode == "walk":
        k = 1 if steps and isinstance(steps[0], PalmStopCheck) else 0      # refuse before anything moves, then walk
        steps[k:k] = [WalkTo(x, y) for x, y in p.legs[0].route]
    if p.legs[-1].mode == "walk":
        c = next(i for i, s in enumerate(steps) if isinstance(s, ClawCmd) and s.cmd == "close")
        steps = steps[:c + 1] + [Legs("stand"), WaitStable()] + [WalkTo(x, y) for x, y in p.legs[-1].route] + \
            [Legs("land"), WaitStable(), ClawCmd("release"), Legs("stand")]
    return Mission(ctx, steps, CLAW_MISSION_FLAGS)
