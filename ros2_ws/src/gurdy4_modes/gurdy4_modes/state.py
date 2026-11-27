"""Shared types: the robot state snapshot the mode manager reads, modes, result codes, energy helpers."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

G = 9.81
RHO = 1.2


class Mode(str, Enum):
    STANDING = "standing"            # on the ground, still, motors disarmed
    WALKING = "walking"
    TAKEOFF = "takeoff"
    FLYING = "flying"                # hover / cruise
    LANDING = "landing"
    EMERGENCY_LAND = "emergency_land"
    STOPPED = "stopped"              # e-stop on the ground: legs hold, motors disarmed, only "reset" leaves it


AIRBORNE = {Mode.TAKEOFF, Mode.FLYING, Mode.LANDING, Mode.EMERGENCY_LAND}


class Code(str, Enum):
    OK = "ok"
    FLIGHT_DISABLED = "flight_disabled"
    WRONG_MODE = "wrong_mode"
    MOVING_TOO_FAST = "moving_too_fast"
    NOT_STABLE = "not_stable"
    PAYLOAD_OVER_LIMIT = "payload_over_limit"
    GRIP_UNCONFIRMED = "grip_unconfirmed"
    CARRY_IN_FLIGHT_OFF = "carry_in_flight_off"
    BATTERY_LOW = "battery_low"
    PERSON_NEAR = "person_near"
    CEILING_LOW = "ceiling_low"
    ALTITUDE_LIMIT = "altitude_limit"
    NO_FLY_ZONE = "no_fly_zone"          # outside the geofence or in / over an avoided room
    LANDING_NOT_CLEAR = "landing_not_clear"
    EMERGENCY = "emergency_in_progress"
    STOPPED = "stopped"


@dataclass
class RobotState:
    t: float = 0.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0               # feet height above the floor (0 = on the ground)
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    roll: float = 0.0            # rad
    pitch: float = 0.0
    feet_contact: int = 4
    battery_pct: float = 100.0
    payload_kg: float = 0.0
    grip_confirmed: bool = False
    armed: bool = False
    leg_pose: str = "stand"

    @property
    def ground_speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    @property
    def tilt_deg(self) -> float:
        return math.degrees(max(abs(self.roll), abs(self.pitch)))


@dataclass
class Result:
    ok: bool
    code: Code = Code.OK
    reason: str = ""
    data: dict = field(default_factory=dict)

    def __bool__(self):
        return self.ok


def total_mass(robot_cfg: dict) -> float:
    return math.fsum(c["mass"] * c.get("count", 1) for c in robot_cfg["components"].values())


def hover_power_w(robot_cfg: dict, payload_kg: float = 0.0) -> float:
    """Same model as gurdy4_core.robot.hover_power_w (+ avionics). Duplicated so this package needs no repo import."""
    r = robot_cfg["rotors"]
    t = (total_mass(robot_cfg) + payload_kg) * G / r["count"]
    ideal = t ** 1.5 / math.sqrt(2 * RHO * math.pi * r["prop_radius"] ** 2)
    return r["count"] * ideal / (r["figure_of_merit"] * r["motor_esc_efficiency"]) + robot_cfg["power"]["avionics_w"]


def walk_power_w(robot_cfg: dict) -> float:
    p = robot_cfg["power"]
    return p["avionics_w"] + p["servo_walk_w"]


def stand_power_w(robot_cfg: dict) -> float:
    p = robot_cfg["power"]
    return p["avionics_w"] + p["servo_stand_w"]


def pct_of_battery(robot_cfg: dict, joules: float) -> float:
    return 100.0 * joules / (robot_cfg["power"]["battery_wh"] * 3600.0)
