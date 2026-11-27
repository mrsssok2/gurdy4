"""Walk or fly, per route leg (design.md 8). Pure function of the leg geometry, the robot state, config and flags.

The route planner (World3D / VLN later) fills a LegInfo: the walking path (None = no walkable path) and the flying path,
each with the facts that make it feasible or not. decide() applies the HARD rules first (safety, physics, battery
reserves), then, only if both are feasible, a cost = time + energy price (+ a fly penalty). Every reason is kept for
the agent's reply.

Energy (from robot.yaml through state.py):
  walking  Wh = walking power (27 W) x length / walk speed                       ~0.075 Wh per metre
  flying   Wh = hover power at this payload x (length / fly speed + takeoff + landing time)
Price of energy: decision.energy_s_per_wh; null = 3600 / walking power, i.e. 1 Wh is worth the walking time it would
buy (about 133 s). Battery reserve rule: after the leg the battery must still cover WALKING HOME (LegInfo.home_walk_m)
and keep battery.reserve_pct; if home cannot be walked to from the goal (a shelf top, past the trench) the flight must
leave at least takeoff_min_pct, so the robot is never stranded where only flying gets it out.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .state import hover_power_w, pct_of_battery, walk_power_w


@dataclass
class LegInfo:
    walk_length_m: float | None            # None: no walking path (blocked / gap / step too high everywhere)
    fly_length_m: float | None             # None: no flying path in the allowed area
    walk_max_step_m: float = 0.0           # highest step on the walking path
    walk_min_width_m: float = 10.0
    fly_min_width_m: float = 10.0          # narrowest gap on the flying path (doorways)
    fly_obstacle_top_m: float = 0.0        # highest thing to fly over
    fly_ceiling_m: float = 10.0            # lowest ceiling / wall top along the flying path
    fly_min_person_dist_m: float = 1e9     # closest person to the flying path (horizontal)
    landing_clear: bool = True             # the end point is a clear landing spot
    via_avoided_room: bool = False         # either path enters / crosses an avoided room (planners should never return one)
    user_pref: str | None = None           # "walk" | "fly" from the instruction, or None
    home_walk_m: float | None = 0.0        # walking distance goal -> home (0 = not checked; None = home not walkable)


@dataclass
class Decision:
    mode: str | None                       # "walk" | "fly" | None (refused)
    reasons: list = field(default_factory=list)
    walk_s: float | None = None
    fly_s: float | None = None
    walk_wh: float | None = None
    fly_wh: float | None = None
    walk_cost_s: float | None = None
    fly_cost_s: float | None = None
    cruise_alt_m: float | None = None
    battery_after_fly_pct: float | None = None
    battery_after_walk_pct: float | None = None
    fly_blockers: list = field(default_factory=list)
    walk_blockers: list = field(default_factory=list)


def _takeoff_land_s(robot_cfg, alt):
    return 3.0 + alt / robot_cfg["speeds"]["climb_mps"] + 2.0 + alt / 0.3 + 3.0


def energy_price_s_per_wh(cfg, robot_cfg) -> float:
    v = cfg["decision"].get("energy_s_per_wh")
    return 3600.0 / walk_power_w(robot_cfg) if v is None else float(v)


def decide(leg: LegInfo, state, cfg: dict, flags: dict, robot_cfg: dict) -> Decision:
    f, b, w, dc = cfg["flight"], cfg["battery"], cfg["walk"], cfg["decision"]
    sp = robot_cfg["speeds"]
    d = Decision(None)
    reserve = b.get("reserve_pct", b["critical_pct"])
    home_pct = (pct_of_battery(robot_cfg, walk_power_w(robot_cfg) * leg.home_walk_m / sp["walk_mps"])
                if leg.home_walk_m else 0.0)

    if leg.via_avoided_room:
        d.reasons.append("the route goes through an avoided room: refused (an avoided room is never entered or flown over)")
        return d

    # ---------------- walking feasibility
    wb = d.walk_blockers
    if leg.walk_length_m is None:
        wb.append("no walkable path")
    else:
        if leg.walk_max_step_m > w["max_step_m"]:
            wb.append(f"a {leg.walk_max_step_m * 100:.0f} cm step (max {w['max_step_m'] * 100:.0f} cm)")
        if leg.walk_min_width_m < w["min_width_m"]:
            wb.append(f"a {leg.walk_min_width_m:.2f} m gap is too narrow to walk")
        d.walk_s = leg.walk_length_m / sp["walk_mps"]
        d.walk_wh = walk_power_w(robot_cfg) * d.walk_s / 3600.0
        d.battery_after_walk_pct = state.battery_pct - pct_of_battery(robot_cfg, d.walk_wh * 3600.0)
        if leg.home_walk_m is None:
            # home is not walkable from the goal: the walk back is not counted, but the reserve still holds (bug found
            # by test_reserve_rules: this branch used to skip the check and accepted a walk ending at -29 %)
            if d.battery_after_walk_pct < reserve:
                wb.append(f"walking there would leave {d.battery_after_walk_pct:.0f} %, under the {reserve} % reserve")
        elif d.battery_after_walk_pct - home_pct < reserve:
            wb.append(f"walking there would leave {d.battery_after_walk_pct:.0f} %, not enough to walk home "
                      f"({home_pct:.0f} %) and keep the {reserve} % reserve")

    # ---------------- flying feasibility
    fb = d.fly_blockers
    if not flags.get("flight_enabled"):
        fb.append("flight is switched off")
    if leg.fly_length_m is None:
        fb.append("no flying path in the allowed area")
    else:
        cap = min(f["max_altitude_indoor_m"], leg.fly_ceiling_m - f["ceiling_margin_m"])
        alt = max(f["takeoff_altitude_m"], leg.fly_obstacle_top_m + f["obstacle_clearance_m"])
        d.cruise_alt_m = alt
        if alt > cap + 1e-9:
            fb.append(f"would need {alt:.2f} m, above the {cap:.2f} m altitude limit")
        if leg.fly_min_width_m < f["min_width_m"]:
            fb.append(f"a {leg.fly_min_width_m:.2f} m gap is too narrow to fly through (needs {f['min_width_m']:.2f} m)")
        if leg.fly_min_person_dist_m < f["person_min_distance_m"]:
            fb.append(f"the flight would pass {leg.fly_min_person_dist_m:.1f} m from a person (min {f['person_min_distance_m']} m)")
        if not leg.landing_clear:
            fb.append("no clear landing spot at the end")
        lim = robot_cfg["payload"]["limit_kg"]
        if state.payload_kg > lim + 1e-9:
            fb.append(f"carrying {state.payload_kg * 1000:.0f} g, over the {lim * 1000:.0f} g flight limit")
        elif state.payload_kg > 0 and not flags.get("carry_in_flight"):
            fb.append("flying with an object is switched off")
        if state.battery_pct < b["takeoff_min_pct"]:
            fb.append(f"battery {state.battery_pct:.0f} % is below the {b['takeoff_min_pct']} % needed to take off")
        d.fly_s = leg.fly_length_m / sp["fly_mps"] + _takeoff_land_s(robot_cfg, alt)
        d.fly_wh = hover_power_w(robot_cfg, state.payload_kg) * d.fly_s / 3600.0
        d.battery_after_fly_pct = state.battery_pct - pct_of_battery(robot_cfg, d.fly_wh * 3600.0)
        if d.battery_after_fly_pct < b["reserve_after_flight_pct"]:
            fb.append(f"the flight would leave {d.battery_after_fly_pct:.0f} % (flight reserve {b['reserve_after_flight_pct']} %)")
        elif leg.home_walk_m is None and d.battery_after_fly_pct < b["takeoff_min_pct"]:
            fb.append(f"it would land where it cannot walk out with {d.battery_after_fly_pct:.0f} %, below the "
                      f"{b['takeoff_min_pct']} % needed to take off again (stranded)")
        elif leg.home_walk_m and d.battery_after_fly_pct - home_pct < reserve:
            fb.append(f"the flight would leave {d.battery_after_fly_pct:.0f} %, not enough to walk home and keep {reserve} %")

    can_walk, can_fly = not wb, not fb
    if not can_walk and not can_fly:
        d.reasons += [f"cannot walk: {'; '.join(wb)}", f"cannot fly: {'; '.join(fb)}"]
        return d
    if leg.user_pref == "fly":
        if can_fly:
            d.mode = "fly"
            d.reasons.append("you asked me to fly")
        else:
            d.mode = "walk"
            d.reasons.append(f"you asked me to fly, but {'; '.join(fb)}; walking instead")
        return d
    if leg.user_pref == "walk":
        if can_walk:
            d.mode = "walk"
            d.reasons.append("you asked me to walk")
        else:
            d.reasons.append(f"you asked me to walk, but {'; '.join(wb)}; I will not fly without being told (say 'fly')")
        return d
    if not can_fly:
        d.mode = "walk"
        d.reasons.append(f"walking ({'; '.join(fb)})")
        return d
    if not can_walk:
        if not flags.get("auto_mode_choice"):
            d.reasons.append(f"walking is impossible ({'; '.join(wb)}); flying would work: say 'fly' to confirm")
            return d
        d.mode = "fly"
        d.reasons.append(f"flying: walking is impossible ({'; '.join(wb)})")
        return d
    # both feasible
    if not flags.get("auto_mode_choice"):
        d.mode = "walk"
        d.reasons.append("walking (automatic flying is switched off)")
        return d
    price = energy_price_s_per_wh(cfg, robot_cfg)
    d.walk_cost_s = d.walk_s + price * d.walk_wh
    d.fly_cost_s = d.fly_s + dc["fly_penalty_s"] + price * d.fly_wh
    if leg.fly_length_m < dc["min_fly_distance_m"]:
        d.mode = "walk"
        d.reasons.append(f"walking: {leg.fly_length_m:.1f} m is too short to be worth a takeoff")
    elif d.fly_cost_s <= (1.0 - dc["fly_gain_min"]) * d.walk_cost_s:
        d.mode = "fly"
        d.reasons.append(f"flying: about {d.fly_s:.0f} s and {d.fly_wh:.2f} Wh instead of {d.walk_s:.0f} s and "
                         f"{d.walk_wh:.2f} Wh walking")
    else:
        d.mode = "walk"
        why = "flying saves too little" if price == 0 else "flying costs too much battery for the time it saves"
        d.reasons.append(f"walking: {why} ({d.fly_s:.0f} s / {d.fly_wh:.2f} Wh flying vs {d.walk_s:.0f} s / "
                         f"{d.walk_wh:.2f} Wh walking)")
    return d
