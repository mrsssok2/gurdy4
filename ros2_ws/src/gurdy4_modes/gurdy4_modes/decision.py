"""Walk or fly, per route leg (design.md 7). Pure function of the leg geometry, the robot state, config and flags.

The route planner (VLN / Nav2 later, a mock today) fills a LegInfo: the walking path (None = no walkable path) and the
flying path, each with the facts that make it feasible or not. decide() applies the HARD rules first (safety, physics),
then, only if both are feasible, a simple time cost with a fly penalty. Every reason is kept for the agent's reply.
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


@dataclass
class Decision:
    mode: str | None                       # "walk" | "fly" | None (refused)
    reasons: list = field(default_factory=list)
    walk_s: float | None = None
    fly_s: float | None = None
    cruise_alt_m: float | None = None
    battery_after_fly_pct: float | None = None
    fly_blockers: list = field(default_factory=list)
    walk_blockers: list = field(default_factory=list)


def _takeoff_land_s(robot_cfg, alt):
    return 3.0 + alt / robot_cfg["speeds"]["climb_mps"] + 2.0 + alt / 0.3 + 3.0


def decide(leg: LegInfo, state, cfg: dict, flags: dict, robot_cfg: dict) -> Decision:
    f, b, w, dc = cfg["flight"], cfg["battery"], cfg["walk"], cfg["decision"]
    sp = robot_cfg["speeds"]
    d = Decision(None)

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
        e_walk = walk_power_w(robot_cfg) * leg.walk_length_m / sp["walk_mps"]
        if state.battery_pct - pct_of_battery(robot_cfg, e_walk) < b["critical_pct"]:
            wb.append("not enough battery to walk it")
        d.walk_s = leg.walk_length_m / sp["walk_mps"]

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
        t_air = leg.fly_length_m / sp["fly_mps"] + _takeoff_land_s(robot_cfg, alt)
        used = pct_of_battery(robot_cfg, hover_power_w(robot_cfg, state.payload_kg) * t_air)
        d.battery_after_fly_pct = state.battery_pct - used
        if d.battery_after_fly_pct < b["reserve_after_flight_pct"]:
            fb.append(f"the flight would leave {d.battery_after_fly_pct:.0f} % (reserve {b['reserve_after_flight_pct']} %)")
        d.fly_s = t_air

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
    fly_cost = d.fly_s + dc["fly_penalty_s"]
    if leg.fly_length_m < dc["min_fly_distance_m"]:
        d.mode = "walk"
        d.reasons.append(f"walking: {leg.fly_length_m:.1f} m is too short to be worth a takeoff")
    elif fly_cost <= (1.0 - dc["fly_gain_min"]) * d.walk_s:
        d.mode = "fly"
        d.reasons.append(f"flying: about {d.fly_s:.0f} s instead of {d.walk_s:.0f} s walking")
    else:
        d.mode = "walk"
        d.reasons.append(f"walking: flying saves too little ({d.fly_s:.0f} s + takeoff cost vs {d.walk_s:.0f} s)")
    return d
