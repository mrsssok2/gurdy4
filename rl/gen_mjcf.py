"""URDF (expanded from the current xacro + robot.yaml) -> MuJoCo MJCF for walking RL.

* Every URDF link becomes a body (fixed joints -> no joint: rigidly attached), with the URDF inertial.
* Actuated: the 12 leg joints (hinge, URDF limits), position servos with force limits = robot.yaml effort
  (KST X12-508 hip yaw 0.61 N.m, X15-1809 hip pitch / knee 2.16 N.m).
* Locked for walking: rotor joints (motors off) and the two claw fingers (closed position irrelevant: no joint).
* Collision: URDF collision geoms (body, guards, femurs, claw, foot spheres); robot geoms do not collide with each
  other (contype 1 / conaffinity 0), only with the floor. Visual geoms: rendering only.
Run in the RL container:  python3 rl/gen_mjcf.py rl/model/gurdy4.urdf > rl/model/gurdy4.xml
"""
from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET

import numpy as np

KP = {"hip_yaw": 15.0, "hip_pitch": 40.0, "knee": 40.0}       # N.m/rad servo stiffness (estimate)
KV = {"hip_yaw": 0.3, "hip_pitch": 0.6, "knee": 0.6}          # N.m.s/rad
ARMATURE = 0.002                                              # reflected rotor inertia (estimate)
LEG_PREFIX = ("hip_yaw_", "hip_pitch_", "knee_")


def vec(s, n=3):
    return [float(x) for x in (s or " ".join(["0"] * n)).split()]


def rpy_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def origin(el):
    o = el.find("origin") if el is not None else None
    if o is None:
        return [0, 0, 0], [1, 0, 0, 0]
    return vec(o.get("xyz")), rpy_quat(*vec(o.get("rpy")))


def geom_attrs(g):
    if g.find("box") is not None:
        return {"type": "box", "size": fmt([x / 2 for x in vec(g.find("box").get("size"))])}
    if g.find("cylinder") is not None:
        c = g.find("cylinder")
        return {"type": "cylinder", "size": fmt([float(c.get("radius")), float(c.get("length")) / 2])}
    if g.find("sphere") is not None:
        return {"type": "sphere", "size": fmt([float(g.find("sphere").get("radius"))])}
    return None


def convert(urdf_text: str, effort: dict) -> str:
    root = ET.fromstring(urdf_text)
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    children = {}
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)
    colors = {m.get("name"): m.find("color").get("rgba") for m in root.findall("material") if m.find("color") is not None}
    mj = ET.Element("mujoco", model="gurdy4")
    ET.SubElement(mj, "compiler", angle="radian", autolimits="true")
    ET.SubElement(mj, "option", timestep="0.002", integrator="implicitfast")
    d = ET.SubElement(mj, "default")
    ET.SubElement(d, "geom", contype="1", conaffinity="0", friction="1.0 0.02 0.001", solref="0.01 1")
    ET.SubElement(d, "joint", damping="0.05", armature=str(ARMATURE))
    asset = ET.SubElement(mj, "asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", rgb1="0.75 0.78 0.82",
                  rgb2="0.62 0.66 0.7", width="512", height="512")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8")
    vis = ET.SubElement(mj, "visual")
    ET.SubElement(vis, "global", offwidth="640", offheight="480")
    wb = ET.SubElement(mj, "worldbody")
    ET.SubElement(wb, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    ET.SubElement(wb, "geom", name="floor", type="plane", size="20 20 0.1", contype="1", conaffinity="1",
                  material="grid")
    actuated = []

    def add_link(parent_el, lname, pos, quat, joint=None):
        b = ET.SubElement(parent_el, "body", name=lname, pos=fmt(pos), quat=fmt(quat))
        if lname == "base_link":
            ET.SubElement(b, "freejoint", name="root")
            ET.SubElement(b, "site", name="imu", pos="0 0 0")
        if joint is not None:
            jt, jn = joint.get("type"), joint.get("name")
            if jt == "revolute" and jn.startswith(LEG_PREFIX):
                lim = joint.find("limit")
                ET.SubElement(b, "joint", name=jn, type="hinge", axis=fmt(vec(joint.find("axis").get("xyz"))),
                              range=f"{float(lim.get('lower'))} {float(lim.get('upper'))}")
                actuated.append(jn)
        L = links[lname]
        ine = L.find("inertial")
        if ine is not None:
            ipos, iquat = origin(ine)
            I = ine.find("inertia")
            full = [float(I.get(k, 0)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
            m = float(ine.find("mass").get("value"))
            if m > 0:
                # fullinertia is in the inertial frame; rotate it by the URDF inertial rpy
                M = np.array([[full[0], full[3], full[4]], [full[3], full[1], full[5]], [full[4], full[5], full[2]]])
                o = ine.find("origin")
                if o is not None and any(abs(x) > 1e-12 for x in vec(o.get("rpy"))):
                    w, x, y, z = iquat
                    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
                    M = R @ M @ R.T
                M = M + np.eye(3) * 1e-7
                ET.SubElement(b, "inertial", pos=fmt(ipos), mass=f"{m:.6g}",
                              fullinertia=fmt([M[0, 0], M[1, 1], M[2, 2], M[0, 1], M[0, 2], M[1, 2]]))
        for k, c in enumerate(L.findall("collision")):
            ga = geom_attrs(c.find("geometry"))
            if ga is None:
                continue
            gp, gq = origin(c)
            name = c.get("name") or f"{lname}_col{k}"
            if ga["type"] == "sphere" and lname.startswith("tibia_"):
                name = f"foot_{lname.split('_')[1]}"
            ET.SubElement(b, "geom", name=name, pos=fmt(gp), quat=fmt(gq), group="3", rgba="0.5 0.5 0.5 0", **ga)
        for c in L.findall("visual"):
            ga = geom_attrs(c.find("geometry"))
            if ga is None:
                continue
            gp, gq = origin(c)
            mat = c.find("material")
            rgba = colors.get(mat.get("name"), "0.7 0.7 0.7 1") if mat is not None else "0.7 0.7 0.7 1"
            ET.SubElement(b, "geom", pos=fmt(gp), quat=fmt(gq), contype="0", conaffinity="0", group="1",
                          mass="0", rgba=rgba, **ga)
        if lname.startswith("foot_"):
            ET.SubElement(b, "site", name=f"{lname}_site", pos="0 0 0", size="0.005")
        for cj in children.get(lname, []):
            cpos, cquat = origin(cj)
            add_link(b, cj.find("child").get("link"), cpos, cquat, cj)

    add_link(wb, "base_link", [0, 0, 0.20], [1, 0, 0, 0])
    act = ET.SubElement(mj, "actuator")
    for jn in actuated:
        kind = next(p for p in LEG_PREFIX if jn.startswith(p))[:-1]
        f = effort[kind]
        ET.SubElement(act, "position", name=f"a_{jn}", joint=jn, kp=str(KP[kind]), kv=str(KV[kind]),
                      forcerange=f"{-f} {f}", ctrlrange="-3 3")
    sens = ET.SubElement(mj, "sensor")
    ET.SubElement(sens, "gyro", name="gyro", site="imu")
    ET.SubElement(sens, "accelerometer", name="acc", site="imu")
    ET.indent(mj)
    return ET.tostring(mj, encoding="unicode")


if __name__ == "__main__":
    import yaml
    urdf = open(sys.argv[1]).read()
    robot = yaml.safe_load(open(sys.argv[2] if len(sys.argv) > 2 else
                                "ros2_ws/src/gurdy4_description/config/robot.yaml"))
    print(convert(urdf, robot["legs"]["effort"]))
