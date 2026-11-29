"""Re-centre the claw over the object after the crouch (flag claw_recentre), with all four feet planted.

Why: held-out claw run 20261128_051223 landed 18.4 mm off (within the +-20 mm claw tolerance), then the crouch leg
sequence moved the body 27 mm + 0.024 rad: the box was 34.5 mm from the claw at the close, the fingers overlapped it by
~3 mm, it was never "seen" / secured. The leg re-placement moved the body 1-3 cm in all three held-out runs.

How: the object's offset from the claw TCP, in the body frame, is cancelled by moving the BODY by inverse kinematics
with every foot fixed in the world (each foot's body-frame position moves by -shift). The step is closed loop in the
mission (re-measure, repeat) because feet can creep.
"""
from __future__ import annotations

import math

import numpy as np

JOINTS = ("hip_yaw", "hip_pitch", "knee")
MAX_SHIFT_M = 0.04          # the leg sequence's body shift, known feasible from the crouch / land poses
MAX_YAW_STEP = math.radians(4.0)   # palm stop: largest body rotation per re-centre step (joint limits checked anyway)
YAW_TOL = math.radians(1.0)        # palm stop: the re-centre also ends square to the target yaw within this
TOL_M = 0.003               # done when the claw is within this of the object (xy)
FINGER_HALF_W = 0.010       # fingers are 20 mm wide along body x (they close along body y)


def offset_body(robot_xy, yaw, obj_xy, tcp_body_xy=(0.0, 0.0)):
    """Object position relative to the claw TCP, in the body frame (x forward, y left)."""
    c, s = math.cos(yaw), math.sin(yaw)
    tcp_w = np.array([robot_xy[0] + c * tcp_body_xy[0] - s * tcp_body_xy[1],
                      robot_xy[1] + s * tcp_body_xy[0] + c * tcp_body_xy[1]])
    e = np.asarray(obj_xy, float) - tcp_w
    return np.array([c * e[0] + s * e[1], -s * e[0] + c * e[1]])


def finger_overlap(ex, box_half_w=0.025):
    """Length (m) of the fingers' 20 mm width that lies over the object, for a body-x offset ex (the fingers centre the
    object along y themselves: coupled claw)."""
    return max(0.0, min(FINGER_HALF_W, ex + box_half_w) - max(-FINGER_HALF_W, ex - box_half_w))


def wrap_mod90(a):
    """Angle difference folded to [-45, 45) deg (a square box looks the same every 90 deg)."""
    h = math.pi / 4
    return (a + h) % (2 * h) - h


def shift_targets(kin, q, shift_xy, max_shift=MAX_SHIFT_M, dyaw=0.0, dz=0.0):
    """Joint targets (4 x 3) that move the body by shift_xy (body frame), rotate it by dyaw (rad, about base_link z)
    and lower it by dz (m) with every foot fixed in the world (each foot's body-frame position: Rz(-dyaw) (p - shift)
    + dz up). Returns (targets, fault). fault != "" if the shift is too large or any target leaves a joint's limits."""
    shift = np.array([shift_xy[0], shift_xy[1], -dz])
    n = len(q)
    if np.linalg.norm(shift[:2]) > max_shift + 1e-9:
        return [list(x) for x in q], f"shift {np.linalg.norm(shift[:2]) * 1000:.0f} mm > {max_shift * 1000:.0f} mm"
    if abs(dyaw) > MAX_YAW_STEP + 1e-9:
        return [list(x) for x in q], f"rotation {math.degrees(dyaw):.1f} deg > {math.degrees(MAX_YAW_STEP):.0f} deg"
    c, s = math.cos(-dyaw), math.sin(-dyaw)
    Rm = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    out, want = [], []
    for i in range(n):
        want.append(Rm @ (kin.foot(i, q[i]) - shift))
        out.append(kin.ik(i, want[-1], q[i]))
    joints = getattr(getattr(kin, "model", None), "joints", {}) or {}
    for i in range(n):
        for j, v in zip(JOINTS, out[i]):
            jt = joints.get(f"{j}_{i}")
            if jt is not None and not (jt.lower - 1e-6 <= v <= jt.upper + 1e-6):
                return [list(x) for x in q], f"{j}_{i} = {v:.3f} rad outside [{jt.lower:.2f}, {jt.upper:.2f}]"
        reached = kin.foot(i, out[i])
        if np.linalg.norm(reached - want[i]) > 1e-4:
            return [list(x) for x in q], f"leg {i} cannot keep its foot planted (IK residual)"
    return out, ""
