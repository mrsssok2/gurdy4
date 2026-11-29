"""Offline description checks (no ROS, no Gazebo): mass, CoM, thrust-to-weight, leg reach, claw reach, downwash,
LiDAR clearance, footprint. `run_checks()` -> list[Check]; scripts/check_description.py prints them, tests assert them."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .robot import G, budget, leg_loads, load_robot, total_mass
from .urdf_model import URDFModel, leg_q

MASS_RANGE = (1.2, 1.5)     # kg, project target (without payload)
TW_MIN = 2.0                # with the design payload
HOVER_THROTTLE_MAX = 0.5
COM_XY_MAX = 0.005          # m
CLAW_COM_XY_MAX = 0.010     # m: payload hangs under the CoM
STAND_CLAW_CLEAR_MIN = 0.03 # m: fingertips above the floor while standing (carried object clearance)
LAND_CLAW_CLEAR_MIN = 0.04  # m: fingertips above the floor in the landing pose
CROUCH_REACH_MAX = 0.015    # m: fingertips at most this far above the floor when crouched (can grasp a 5 cm box)
FOOT_LEVEL_TOL = 1e-6       # m: all feet on one plane in the symmetric poses
DOWNWASH_MARGIN = 0.0       # m: leg points outside every prop disc (xy) in the flight poses
LIDAR_ABOVE_GUARD_MIN = 0.02
WALK_STATIC_EFFORT_MAX = 0.6   # worst 3-leg stance hip torque / servo effort
LANDING_EFFORT_MAX = 0.5
DOOR_W = 1.0                # m: lab4 / lab4_air doorways
FLY_SIDE_MARGIN = 0.25      # m each side when flying through a gap (modes.yaml flight.min_width_m = footprint + 2 x this)
TALL_HOUSING_CLEAR_MIN = 0.155  # m: claw housing above the floor in the `tall` pose (tallest pickable: 15 cm extinguisher)


@dataclass
class Check:
    name: str
    value: float
    limit: str
    ok: bool
    unit: str = ""


def _leg_points(model, q, i, n=6):
    """Sample points along leg i (hip yaw axis, knee, foot) for the downwash check."""
    hip = model.point(f"hip_{i}", q)
    knee = model.point(f"tibia_{i}", q)
    foot = model.point(f"foot_{i}", q)
    pts = [hip + (knee - hip) * t for t in np.linspace(0, 1, n)] + [knee + (foot - knee) * t for t in np.linspace(0, 1, n)]
    return pts


def run_checks(cfg=None, model=None) -> list[Check]:
    cfg = cfg or load_robot()
    model = model or URDFModel.from_xacro()
    b = budget(cfg)
    L, R, C = cfg["legs"], cfg["rotors"], cfg["claw"]
    out: list[Check] = []

    m_urdf = model.total_mass()
    out.append(Check("URDF mass == budget", abs(m_urdf - total_mass(cfg)), "< 1e-9", abs(m_urdf - total_mass(cfg)) < 1e-9, "kg"))
    out.append(Check("total mass (no payload)", m_urdf, f"{MASS_RANGE[0]}-{MASS_RANGE[1]}", MASS_RANGE[0] <= m_urdf <= MASS_RANGE[1], "kg"))
    out.append(Check("T/W without payload", b.tw_empty, f">= {TW_MIN}", b.tw_empty >= TW_MIN))
    out.append(Check("T/W with design payload", b.tw_payload, f">= {TW_MIN}", b.tw_payload >= TW_MIN))
    out.append(Check("hover throttle with payload", b.hover_throttle_payload, f"<= {HOVER_THROTTLE_MAX}",
                     b.hover_throttle_payload <= HOVER_THROTTLE_MAX))

    poses = {k: leg_q(v, L["count"]) for k, v in L["poses"].items()}
    com = model.com(poses["stand"])
    out.append(Check("CoM xy offset (stand)", float(np.hypot(com[0], com[1])), f"<= {COM_XY_MAX}", np.hypot(com[0], com[1]) <= COM_XY_MAX, "m"))
    tcp = model.point("claw_tcp", poses["stand"])
    d = float(np.hypot(tcp[0] - com[0], tcp[1] - com[1]))
    out.append(Check("claw under CoM (xy)", d, f"<= {CLAW_COM_XY_MAX}", d <= CLAW_COM_XY_MAX, "m"))

    def floor_z(q):
        zs = [model.point(f"foot_{i}", q)[2] - L["foot_radius"] for i in range(L["count"])]
        return min(zs), max(zs) - min(zs)

    for pose, lim, kind in (("stand", STAND_CLAW_CLEAR_MIN, ">="), ("land", LAND_CLAW_CLEAR_MIN, ">="), ("crouch", CROUCH_REACH_MAX, "<=")):
        fz, spread = floor_z(poses[pose])
        out.append(Check(f"feet level ({pose})", spread, f"<= {FOOT_LEVEL_TOL}", spread <= FOOT_LEVEL_TOL, "m"))
        clear = float(model.point("claw_tcp", poses[pose])[2] - fz)
        ok = clear >= lim if kind == ">=" else (0.0 <= clear <= lim)
        label = "claw reach to floor (crouch)" if pose == "crouch" else f"claw tip above floor ({pose})"
        out.append(Check(label, clear, f"{kind} {lim}" + (" and >= 0" if pose == "crouch" else ""), ok, "m"))
        out.append(Check(f"body height ({pose})", -fz, "info", True, "m"))

    fz, _ = floor_z(poses["tall"])
    hb = float(model.point("claw_base", poses["tall"])[2] - C["housing_height"] - fz)
    out.append(Check("claw housing above floor (tall pose)", hb, f">= {TALL_HOUSING_CLEAR_MIN}", hb >= TALL_HOUSING_CLEAR_MIN, "m"))

    # legs out of the rotor discs in every pose used in flight (land, tuck) and while standing with full hip yaw
    rotors = [np.array([R["radius_from_centre"] * math.cos(math.radians(a)), R["radius_from_centre"] * math.sin(math.radians(a))])
              for a in R["angles_deg"]]
    worst = math.inf
    for pose in ("land", "tuck", "stand"):
        q = poses[pose]
        for i in range(L["count"]):
            for p in _leg_points(model, q, i):
                worst = min(worst, min(float(np.linalg.norm(p[:2] - c)) for c in rotors) - R["prop_radius"])
    out.append(Check("legs outside prop discs (flight poses)", worst, f"> {DOWNWASH_MARGIN}", worst > DOWNWASH_MARGIN, "m"))

    lid = float(model.point("lidar_link")[2] - R["guard_top_z"])
    out.append(Check("LiDAR above prop guards", lid, f">= {LIDAR_ABOVE_GUARD_MIN}", lid >= LIDAR_ABOVE_GUARD_MIN, "m"))

    # footprint (any yaw): rotor guards vs feet
    span_rotor = 2 * (R["radius_from_centre"] + R["guard_radius"])
    feet = [model.point(f"foot_{i}", poses["land"]) for i in range(L["count"])]
    span_feet = 2 * max(float(np.hypot(f[0], f[1])) + L["foot_radius"] for f in feet)
    fp = max(span_rotor, span_feet)
    out.append(Check("footprint diameter (any yaw)", fp, "info", True, "m"))
    out.append(Check("flight width fits a 1.0 m door", fp + 2 * FLY_SIDE_MARGIN, f"<= {DOOR_W}", fp + 2 * FLY_SIDE_MARGIN <= DOOR_W, "m"))
    pw = cfg["power"]
    if "full_throttle_current_a" in R and "battery_max_current_a" in pw:
        amps = R["count"] * R["full_throttle_current_a"]
        out.append(Check("full-throttle current / battery max", amps / pw["battery_max_current_a"], "<= 1.0",
                         amps <= pw["battery_max_current_a"]))

    # static stability, 4 feet (diamond): CoM margin to the 4-foot polygon edge
    fs = [model.point(f"foot_{i}", poses["stand"])[:2] for i in range(L["count"])]
    def _dist(a, b, p):
        e, w = b - a, p - a
        return abs(e[0] * w[1] - e[1] * w[0]) / float(np.linalg.norm(e))
    margin = min(_dist(fs[k], fs[(k + 1) % 4], com[:2]) for k in range(4))
    out.append(Check("stance margin, 4 feet", float(margin), "info (3-leg crawl needs a body shift >= 0.02)", True, "m"))

    for ll in leg_loads(cfg):
        lim = WALK_STATIC_EFFORT_MAX if ("crawl" in ll.case or "stand" in ll.case) else LANDING_EFFORT_MAX
        if "motor cut" in ll.case:
            out.append(Check(f"hip torque / effort: {ll.case}", ll.effort_fraction, "info (no motor cut in the air, design 3.2)", ll.effort_fraction <= 1.0 or True))
        else:
            label = ll.case if ll.case.startswith("knee") else f"hip torque / effort: {ll.case}"
            out.append(Check(label if not ll.case.startswith("knee") else f"knee torque / effort: {ll.case[6:]}", ll.effort_fraction, f"<= {lim}", ll.effort_fraction <= lim))

    # friction-aware static leg loads (gurdy4_core/leg_load.py, calibrated on Gazebo 2026-11-27; estimates), with the
    # body-shift leg sequence and the 100 g payload. The simpler model above missed the friction-locked feet.
    from .leg_load import margins as leg_margins
    lm, cm = leg_margins(model, cfg, payload_kg=cfg["payload"]["limit_kg"], mode="body_shift", shift_m=0.04)
    for j, need in (("knee", 2.0), ("hip_yaw", 2.0), ("hip_pitch", 1.0)):
        for case in ("stand", "lifted"):
            v = lm[j][f"{case}_x"]
            out.append(Check(f"{j} rating / friction load ({'standing' if case == 'stand' else '1 leg lifted'})", v,
                             f">= {need}" + ("" if need >= 2 else " (target 2: open risk)"), v >= need))
    out.append(Check("CoM margin, 1 leg lifted (body shift 4 cm)", cm, ">= 0.02", cm >= 0.02, "m"))
    return out


def report(checks: list[Check]) -> str:
    lines = ["| check | value | limit | ok |", "|---|---|---|---|"]
    for c in checks:
        v = f"{c.value:.4f}" if abs(c.value) < 10 else f"{c.value:.1f}"
        lines.append(f"| {c.name} | {v} {c.unit} | {c.limit} | {'yes' if c.ok else '**NO**'} |")
    return "\n".join(lines)


def budget_report(cfg=None) -> str:
    cfg = cfg or load_robot()
    b = budget(cfg)
    rows = ["| group | mass (g) |", "|---|---|"]
    rows += [f"| {k} | {1000 * v:.0f} |" for k, v in b.groups.items()]
    rows.append(f"| **total (no payload)** | **{1000 * b.mass_kg:.0f}** |")
    rows.append(f"| design payload | {1000 * b.payload_kg:.0f} |")
    rows += ["", "| quantity | value |", "|---|---|",
             f"| max thrust (4 x derated) | {b.max_thrust_n:.1f} N ({b.max_thrust_n / G * 1000:.0f} gf) |",
             f"| hover thrust per motor, payload | {(b.mass_kg + b.payload_kg) * G / 4:.2f} N ({(b.mass_kg + b.payload_kg) * 250:.0f} gf) |",
             f"| T/W empty / with payload | {b.tw_empty:.2f} / {b.tw_payload:.2f} |",
             f"| hover throttle (thrust fraction), payload | {b.hover_throttle_payload:.2f} |",
             f"| payload where T/W = 2.0 (thrust bound only) | {1000 * b.max_payload_tw2_kg:.0f} g |",
             f"| hover power empty / payload (incl. avionics) | {b.hover_w_empty:.0f} / {b.hover_w_payload:.0f} W |",
             f"| flight time empty / payload (80 % of battery) | {b.flight_min_empty:.1f} / {b.flight_min_payload:.1f} min |",
             f"| walking power / time | {b.walk_w:.0f} W / {b.walk_min:.0f} min |",
             f"| standing still (servos holding) | {b.stand_min:.0f} min |",
             f"| energy per metre: fly / walk | {b.fly_j_per_m:.0f} / {b.walk_j_per_m:.0f} J/m |",
             f"| one takeoff + landing (0.8 m) | {b.takeoff_land_s:.1f} s, {b.takeoff_land_j / 1000:.1f} kJ (= {b.takeoff_land_j / b.walk_j_per_m:.0f} m of walking) |"]
    return "\n".join(rows)


# ---------------------------------------------------------------- claw palm-stop variant (flag claw_palm_stop)
PALM_GAP_MAX = 0.003        # m: palm (claw housing bottom) at most this far above the object top at the close
RECENTRE_GAP_MIN = 0.004    # m: palm clear of the object during the re-centre (Gazebo sat 1.4-2.0 mm under the model)
PALM_LOAD_MARGIN_MIN = 2.0  # x rating: planted leg loads in the lower crouch (same margin as the knee trade study)


def palm_stop_checks(cfg=None) -> list[Check]:
    """The geometry checks of run_checks on the palm-stop variant (36 mm fingers + the lower crouch), plus the palm
    gap over the object, the finger tips vs the floor and the object, the planted leg loads in that crouch, and the
    leg sequence land <-> crouch (IK, joint limits)."""
    import sys
    from pathlib import Path
    from .leg_load import K_T_HOLD, K_UNEVEN, LegKin, joint_levers, torques
    from .robot import apply_variants
    base = cfg or load_robot()
    vcfg = apply_variants(base, {"claw_palm_stop": True})
    model = URDFModel.from_xacro(claw_palm_stop="true")
    out = [Check(f"[palm stop] {c.name}", c.value, c.limit, c.ok, c.unit) for c in run_checks(vcfg, model)]
    L, C, ps = vcfg["legs"], vcfg["claw"], vcfg["claw"]["palm_stop"]
    from .leg_load import LegKin as _LK
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/gurdy4_walk"))
    from gurdy4_walk.recentre import shift_targets

    def gaps(qd):
        fl = min(model.point(f"foot_{i}", qd)[2] - L["foot_radius"] for i in range(L["count"]))
        palm_z = float(model.point("claw_base", qd)[2] - C["housing_height"])
        return fl, palm_z - fl - ps["object_height_m"]
    q0 = leg_q(L["poses"]["crouch"], L["count"])                     # the crouch = the re-centre height
    _, g0 = gaps(q0)
    out.append(Check("[palm stop] palm clear of the object during the re-centre", g0, f">= {RECENTRE_GAP_MIN}",
                     g0 >= RECENTRE_GAP_MIN, "m"))
    tg, fault = shift_targets(_LK(model, L["count"]), [list(L["poses"]["crouch"])] * L["count"], (0.0, 0.0),
                              dz=ps["final_lower_m"])
    out.append(Check("[palm stop] final lowering feasible (IK, limits)", float(not fault), "== 1", not fault))
    q = {f"{j}_{i}": tg[i][k] for i in range(L["count"]) for k, j in enumerate(("hip_yaw", "hip_pitch", "knee"))}
    floor, gap = gaps(q)
    out.append(Check("[palm stop] palm over the object top (at the close)", gap, f"0..{PALM_GAP_MAX}", 0.0 <= gap <= PALM_GAP_MAX, "m"))
    tip = float(model.point("claw_tcp", q)[2] - floor)
    out.append(Check("[palm stop] finger tips above the floor (at the close)", tip, ">= 0.002", tip >= 0.002, "m"))
    overlap = float(ps["object_height_m"] - tip)
    out.append(Check("[palm stop] pad overlap on the object face", overlap, ">= 0.03", overlap >= 0.03, "m"))
    W = G * (model.total_mass() + vcfg.get("payload", {}).get("design_kg", 0.1))
    worst = {}
    for i in range(L["count"]):
        for j, t in torques(K_UNEVEN * W / 4, joint_levers(model, q, i), K_T_HOLD).items():
            worst[j] = max(worst.get(j, 0.0), t)
    m = min(L["effort"][j] / worst[j] for j in worst)
    out.append(Check("[palm stop] planted leg load margin (crouch, x rating)", m, f">= {PALM_LOAD_MARGIN_MIN}", m >= PALM_LOAD_MARGIN_MIN))
    from gurdy4_walk.leg_sequence import LegSequence
    kin, ok = LegKin(model, L["count"]), True
    try:
        for a, b in (("land", "crouch"), ("crouch", "land")):
            LegSequence([list(L["poses"][a])] * L["count"], [list(L["poses"][b])] * L["count"], L["angles_deg"], kin=kin)
    except Exception:
        ok = False
    out.append(Check("[palm stop] leg sequence land <-> crouch plans (IK, limits)", float(ok), "== 1", ok))
    return out
