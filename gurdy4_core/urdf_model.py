"""Expand the xacro and do forward kinematics on the URDF in plain numpy (no ROS): link poses, total mass, centre of
mass, foot / claw / sensor positions for a set of joint angles. Used by scripts/check_description.py and the tests."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from .robot import ROBOT_YAML, XACRO


def expand_xacro(robot_yaml=ROBOT_YAML, **args) -> str:
    import xacro
    mappings = {"robot_yaml": str(robot_yaml), **{k: str(v).lower() if isinstance(v, bool) else str(v) for k, v in args.items()}}
    return xacro.process_file(str(XACRO), mappings=mappings).toprettyxml(indent="  ")


def _vec(s, n=3, default=0.0):
    return np.array([float(v) for v in s.split()]) if s else np.full(n, default)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, q):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def _tf(xyz, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, xyz
    return T


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray      # 4x4
    axis: np.ndarray
    lower: float
    upper: float


class URDFModel:
    def __init__(self, urdf_text: str):
        self.root = ET.fromstring(urdf_text)
        self.links = {l.get("name"): l for l in self.root.findall("link")}
        self.joints: dict[str, Joint] = {}
        for j in self.root.findall("joint"):
            o = j.find("origin")
            xyz = _vec(o.get("xyz") if o is not None else None)
            rpy = _vec(o.get("rpy") if o is not None else None)
            ax = j.find("axis")
            lim = j.find("limit")
            self.joints[j.get("name")] = Joint(
                j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                _tf(xyz, _rpy(*rpy)), _vec(ax.get("xyz") if ax is not None else "1 0 0"),
                float(lim.get("lower", "-inf")) if lim is not None else -math.inf,
                float(lim.get("upper", "inf")) if lim is not None else math.inf)
        self.by_child = {j.child: j for j in self.joints.values()}
        roots = set(self.links) - set(self.by_child)
        assert len(roots) == 1, roots
        self.root_link = roots.pop()

    @classmethod
    def from_xacro(cls, **args):
        return cls(expand_xacro(**args))

    def movable(self):
        return [j for j in self.joints.values() if j.type in ("revolute", "prismatic", "continuous")]

    def link_tf(self, q: dict | None = None) -> dict:
        q = q or {}
        out = {self.root_link: np.eye(4)}

        def tf(link):
            if link in out:
                return out[link]
            j = self.by_child[link]
            T = tf(j.parent) @ j.origin
            v = q.get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                T = T @ _tf(np.zeros(3), _axis_angle(j.axis, v))
            elif j.type == "prismatic":
                T = T @ _tf(j.axis / np.linalg.norm(j.axis) * v, np.eye(3))
            out[link] = T
            return T

        for name in self.links:
            tf(name)
        return out

    def inertials(self):
        for name, l in self.links.items():
            i = l.find("inertial")
            if i is None:
                continue
            o = i.find("origin")
            yield name, float(i.find("mass").get("value")), _vec(o.get("xyz") if o is not None else None)

    def total_mass(self) -> float:
        return math.fsum(m for _, m, _ in self.inertials())

    def com(self, q: dict | None = None, extra=()) -> np.ndarray:
        """Centre of mass in base_link; extra = [(mass, xyz)] point masses (e.g. the payload)."""
        T = self.link_tf(q)
        s, mt = np.zeros(3), 0.0
        for name, m, c in self.inertials():
            s += m * (T[name] @ np.append(c, 1.0))[:3]
            mt += m
        for m, p in extra:
            s += m * np.asarray(p, float)
            mt += m
        return s / mt

    def composite(self, q: dict | None = None, extra=(), exclude_prefix=()):
        """Rigid-body mass, CoM and inertia (about the CoM, base_link axes) of the whole robot frozen in pose q.
        extra = [(mass, xyz)] point masses (payload at the claw). Links whose name starts with exclude_prefix are skipped
        (e.g. the spinning rotor links, whose mass the motor model carries separately)."""
        T = self.link_tf(q)
        items = []
        for name, l in self.links.items():
            i = l.find("inertial")
            if i is None or name.startswith(tuple(exclude_prefix)):
                continue
            o = i.find("origin")
            c = _vec(o.get("xyz") if o is not None else None)
            rpy = _vec(o.get("rpy") if o is not None else None)
            e = i.find("inertia")
            I = np.array([[float(e.get("ixx")), float(e.get("ixy")), float(e.get("ixz"))],
                          [float(e.get("ixy")), float(e.get("iyy")), float(e.get("iyz"))],
                          [float(e.get("ixz")), float(e.get("iyz")), float(e.get("izz"))]])
            R = T[name][:3, :3] @ _rpy(*rpy)
            items.append((float(i.find("mass").get("value")), (T[name] @ np.append(c, 1.0))[:3], R @ I @ R.T))
        for m, p in extra:
            items.append((m, np.asarray(p, float), np.zeros((3, 3))))
        M = sum(m for m, _, _ in items)
        com = sum(m * p for m, p, _ in items) / M
        J = np.zeros((3, 3))
        for m, p, I in items:
            d = p - com
            J += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        return M, com, J

    def point(self, link: str, q: dict | None = None, offset=(0, 0, 0)) -> np.ndarray:
        return (self.link_tf(q)[link] @ np.append(np.asarray(offset, float), 1.0))[:3]


def leg_q(pose: list[float], n_legs: int = 4) -> dict:
    """[hip_yaw, hip_pitch, knee] applied to every leg -> joint dict."""
    q = {}
    for i in range(n_legs):
        q[f"hip_yaw_{i}"], q[f"hip_pitch_{i}"], q[f"knee_{i}"] = pose
    return q
