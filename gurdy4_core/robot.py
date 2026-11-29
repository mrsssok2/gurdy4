"""Robot config loader + the mass / thrust / power / landing budget (pure Python + yaml; no ROS).

All numbers derive from ros2_ws/src/gurdy4_description/config/robot.yaml: part masses from datasheets or estimates
(each tagged), hover power interpolated in a MEASURED thrust/power table of the chosen motor + prop (third-party
testbench at 6S). Nothing is weighed or measured by us yet (docs/parts.md).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DESC = ROOT / "ros2_ws/src/gurdy4_description"
ROBOT_YAML = DESC / "config/robot.yaml"
XACRO = DESC / "urdf/gurdy4.urdf.xacro"
G = 9.81
RHO = 1.2  # kg/m^3, indoor air


def load_robot(path: Path | str = ROBOT_YAML) -> dict:
    return yaml.safe_load(Path(path).read_text())


def apply_variants(cfg: dict, flags: dict | None) -> dict:
    """robot.yaml with the per-run geometry variants of the flags that are on (a copy; the file never changes).
    claw_palm_stop: claw.finger_length and legs.poses.crouch from claw.palm_stop (the xacro takes claw_palm_stop:=true
    for the same finger length)."""
    import copy
    if not (flags or {}).get("claw_palm_stop"):
        return cfg
    c = copy.deepcopy(cfg)
    ps = c["claw"]["palm_stop"]
    c["claw"]["finger_length"] = ps["finger_length"]
    c["legs"]["poses"]["crouch"] = list(ps["crouch"])
    c["claw"]["variant"] = "palm_stop"
    return c


def link_masses(cfg: dict) -> dict:
    """kind of link -> mass of ONE instance (e.g. 'femur' -> 0.035)."""
    out: dict = {}
    for c in cfg["components"].values():
        out[c["link"]] = out.get(c["link"], 0.0) + c["mass"]
    return out


def total_mass(cfg: dict) -> float:
    return math.fsum(c["mass"] * c.get("count", 1) for c in cfg["components"].values())


def group_masses(cfg: dict) -> dict:
    """Budget groups for the design table (kg, all instances)."""
    groups = {
        "frame + arms": ("frame_plates", "arms"),
        "motors + props + guards": ("motor_stator", "motor_bell_prop", "prop_guard"),
        "battery": ("battery",),
        "avionics (FC, ESC, SBC, wiring)": ("fc_imu_baro", "esc_4in1", "companion_sbc", "wiring_bec"),
        "legs (4 x 3 servos + links)": ("hip_yaw_servo", "hip_bracket", "hip_pitch_servo", "femur_link", "knee_servo", "tibia_foot"),
        "claw": ("claw_servo_mount", "claw_fingers"),
        "sensors (LiDAR, RGB-D, down cam, flow/ToF)": ("lidar_2d", "front_rgbd", "down_camera", "flow_tof"),
    }
    comps = cfg["components"]
    used = {k for v in groups.values() for k in v}
    missing = set(comps) - used
    if missing:
        raise ValueError(f"components not in any budget group: {sorted(missing)}")
    return {g: math.fsum(comps[k]["mass"] * comps[k].get("count", 1) for k in ks) for g, ks in groups.items()}


def rotor_power_w(thrust_g: float, cfg: dict) -> float:
    """Electrical power of ONE rotor making `thrust_g` (after guard losses): linear interpolation in the measured
    [thrust g, W] table; beyond the table -> inf (cannot make that thrust)."""
    r = cfg["rotors"]
    t = thrust_g / r["guard_thrust_factor"]
    tab = r["thrust_table"]
    if t <= tab[0][0]:
        return tab[0][1]
    for (t0, p0), (t1, p1) in zip(tab, tab[1:]):
        if t <= t1:
            return p0 + (p1 - p0) * (t - t0) / (t1 - t0)
    return math.inf


def hover_power_w(thrust_total_n: float, cfg: dict) -> float:
    """Electrical hover power of all rotors (no avionics)."""
    n = cfg["rotors"]["count"]
    return n * rotor_power_w(thrust_total_n / n / G * 1000.0, cfg)


@dataclass
class Budget:
    mass_kg: float
    payload_kg: float
    max_thrust_n: float
    tw_empty: float
    tw_payload: float
    hover_throttle_payload: float          # hover thrust / max thrust (want <= 0.5)
    hover_w_empty: float
    hover_w_payload: float
    flight_min_empty: float
    flight_min_payload: float
    walk_w: float
    walk_min: float
    stand_min: float
    fly_j_per_m: float
    walk_j_per_m: float
    takeoff_land_j: float                  # fixed energy of one takeoff + landing
    takeoff_land_s: float
    max_payload_tw2_kg: float              # payload at which T/W drops to 2.0 (thrust-only bound)
    groups: dict = field(default_factory=dict)


def takeoff_land_time_s(cfg: dict, altitude_m: float = 0.8) -> float:
    """Spin-up + checks 3 s, climb, settle 2 s, descent at 0.3 m/s, touchdown + spin-down 3 s."""
    return 3.0 + altitude_m / cfg["speeds"]["climb_mps"] + 2.0 + altitude_m / 0.3 + 3.0


def budget(cfg: dict | None = None, altitude_m: float = 0.8) -> Budget:
    cfg = cfg or load_robot()
    m = total_mass(cfg)
    p = cfg["payload"]["design_kg"]
    tmax = cfg["rotors"]["count"] * cfg["rotors"]["max_thrust_n"]
    pw = cfg["power"]
    e_wh = pw["battery_wh"] * pw["usable_fraction"]
    hov_e = hover_power_w(m * G, cfg) + pw["avionics_w"]
    hov_p = hover_power_w((m + p) * G, cfg) + pw["avionics_w"]
    walk_w = pw["avionics_w"] + pw["servo_walk_w"]
    tl_s = takeoff_land_time_s(cfg, altitude_m)
    return Budget(
        mass_kg=m, payload_kg=p, max_thrust_n=tmax,
        tw_empty=tmax / (m * G), tw_payload=tmax / ((m + p) * G),
        hover_throttle_payload=(m + p) * G / tmax,
        hover_w_empty=hov_e, hover_w_payload=hov_p,
        flight_min_empty=60 * e_wh / hov_e, flight_min_payload=60 * e_wh / hov_p,
        walk_w=walk_w, walk_min=60 * e_wh / walk_w,
        stand_min=60 * e_wh / (pw["avionics_w"] + pw["servo_stand_w"]),
        fly_j_per_m=hov_p / cfg["speeds"]["fly_mps"],         # forward flight ~ hover power at low speed (conservative)
        walk_j_per_m=walk_w / cfg["speeds"]["walk_mps"],
        takeoff_land_j=hov_p * tl_s, takeoff_land_s=tl_s,
        max_payload_tw2_kg=tmax / (2 * G) - m,
        groups=group_masses(cfg),
    )


# ------------------------------------------------------------------ landing / stance loads
@dataclass
class LegLoad:
    case: str
    force_per_leg_n: float
    hip_pitch_torque_nm: float
    effort_fraction: float


def leg_loads(cfg: dict | None = None, payload: bool = True) -> list[LegLoad]:
    """Hip-pitch torque = vertical foot force x horizontal femur lever (tibia vertical => knee torque ~ 0 in these poses).
    Cases: 4-leg stand, 3-leg crawl stance (worst leg ~ half the weight after the body shift), normal landing
    (thrust held at 80 % of hover until 4-foot contact; 0.3 m/s, 3 cm foot spring; 2 feet first), motor cut at 0.15 m
    (free fall 1.7 m/s, 5 cm stop: spring + servo give; 4 feet)."""
    cfg = cfg or load_robot()
    L = cfg["legs"]
    m = total_mass(cfg) + (cfg["payload"]["design_kg"] if payload else 0.0)
    lever = L["femur"] * math.cos(cfg["legs"]["poses"]["land"][1])
    lever_stand = L["femur"]
    eff = L["effort"]["hip_pitch"]

    def mk(case, f, lev):
        t = f * lev
        return LegLoad(case, f, t, t / eff)

    v_land, d_spring = 0.3, 0.03
    a_land = v_land ** 2 / (2 * d_spring)
    f_land = m * (a_land + 0.2 * G) / 2
    v_cut = math.sqrt(2 * G * 0.15)
    a_cut = v_cut ** 2 / (2 * 0.05)
    f_cut = m * (G + a_cut) / 4
    knee_eff = L["effort"]["knee"]
    f_crawl = m * G / 2
    knee_t = f_crawl * L["tibia"] * math.sin(math.radians(20))   # tibia 20 deg off vertical mid-step (estimate)
    return [
        LegLoad("knee, crawl worst leg, tibia 20 deg", f_crawl, knee_t, knee_t / knee_eff),
        mk("stand, 4 legs", m * G / 4, lever_stand),
        mk("crawl, worst leg of 3", m * G / 2, lever_stand),
        mk("normal landing, 2 feet first", f_land, lever),
        mk("motor cut at 0.15 m, 4 feet", f_cut, lever),
    ]
