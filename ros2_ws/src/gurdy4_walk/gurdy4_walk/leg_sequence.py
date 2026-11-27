"""One-leg-at-a-time pose change on the ground (flag `leg_step_sequence`, default off).

Why: the first Gazebo claw run (2026-11-27) could not reach the landing pose from stand: all four feet had to slide
outward on the floor at once, and the knees stalled at their rated 0.61 N.m. Here each foot is LIFTED clear while the
other three carry the weight, swung to its target, placed, and only then the next leg moves; a final settle follows.
The servo rating, foot friction and the manager's leg check (tolerance, "all legs at the pose before arming") are
unchanged; the robot backend only reports the pose reached when the whole sequence is done.

Per leg i (order front, back, left, right):
  shift   the two NEIGHBOUR legs yaw support_yaw_rad towards leg i. The feet form a diamond, so with leg i lifted the
          centre of mass would sit exactly on the line between the neighbours (marginal); the shift moves that line
          past the CoM (about 4 cm of margin at 0.25 rad).
  lift    leg i: hip pitch -lift_rad (femur up), knee +lift_rad (tibia stays vertical): foot ~1.6 cm off the floor
  swing   leg i to its target pose, still lifted
  place   leg i at its target pose
  unshift neighbours back to their target yaw
then settle. A phase ends when every joint is within tol_rad of the phase target and min_phase_s has passed; a phase
longer than phase_timeout_s is a fault (the backend keeps reporting "moving", so the manager's leg timeout cancels).
"""
from __future__ import annotations

import math

JOINTS = ("hip_yaw", "hip_pitch", "knee")
DEFAULTS = dict(lift_rad=0.2, support_yaw_rad=0.25, tol_rad=0.05, min_phase_s=0.3, phase_timeout_s=2.0,
                settle_s=0.5, order=(0, 2, 1, 3))


def names(n_legs=4):
    return [f"{j}_{i}" for i in range(n_legs) for j in JOINTS]


class LegSequence:
    def __init__(self, q_from: list, q_to: list, leg_angles_deg: list, params: dict | None = None):
        """q_from / q_to: per leg [hip_yaw, hip_pitch, knee] (4 x 3)."""
        p = {**DEFAULTS, **(params or {})}
        self.p = p
        n = len(q_to)
        self.cmd = [list(map(float, q)) for q in q_from]
        self.to = [list(map(float, q)) for q in q_to]
        self.phases = []                                   # (label, targets 4 x 3)
        cur = [list(q) for q in self.cmd]
        a = [math.radians(x) for x in leg_angles_deg]
        for i in p["order"]:
            nb = [(i - 1) % n, (i + 1) % n]
            shifted = [list(q) for q in cur]
            for k in nb:
                d = math.atan2(math.sin(a[i] - a[k]), math.cos(a[i] - a[k]))
                shifted[k][0] = cur[k][0] + math.copysign(p["support_yaw_rad"], d)
            self.phases.append((f"leg {i}: shift", shifted))
            lift = [list(q) for q in shifted]
            lift[i] = [cur[i][0], cur[i][1] - p["lift_rad"], cur[i][2] + p["lift_rad"]]
            self.phases.append((f"leg {i}: lift", lift))
            swing = [list(q) for q in lift]
            swing[i] = [self.to[i][0], self.to[i][1] - p["lift_rad"], self.to[i][2] + p["lift_rad"]]
            self.phases.append((f"leg {i}: swing", swing))
            place = [list(q) for q in swing]
            place[i] = list(self.to[i])
            self.phases.append((f"leg {i}: place", place))
            un = [list(q) for q in place]
            for k in nb:
                un[k][0] = cur[k][0]
            self.phases.append((f"leg {i}: unshift", un))
            cur = un
        self.k = 0
        self.t_phase = 0.0
        self.settle_t = 0.0
        self.done = False
        self.fault = ""
        self.log: list = []

    @property
    def label(self):
        return "settle" if self.k >= len(self.phases) else self.phases[self.k][0]

    def targets(self):
        return self.to if self.k >= len(self.phases) else self.phases[self.k][1]

    def update(self, dt, q_meas: list | None):
        """q_meas: measured per-leg joints (4 x 3), or None if unknown. Returns the joint targets to command."""
        if self.done or self.fault:
            return self.targets()
        tg = self.targets()
        self.t_phase += dt
        reached = q_meas is not None and all(abs(q_meas[i][j] - tg[i][j]) <= self.p["tol_rad"]
                                             for i in range(len(tg)) for j in range(3))
        if self.k >= len(self.phases):
            self.settle_t = self.settle_t + dt if reached else 0.0
            if self.settle_t >= self.p["settle_s"]:
                self.done = True
                self.log.append("done")
            elif self.t_phase > self.p["phase_timeout_s"] + self.p["settle_s"]:
                self.fault = "settle: joints not at the pose"
        elif reached and self.t_phase >= self.p["min_phase_s"]:
            self.log.append(f"{self.label} {self.t_phase:.2f} s")
            self.k += 1
            self.t_phase = 0.0
        elif self.t_phase > self.p["phase_timeout_s"]:
            worst = max(((abs(q_meas[i][j] - tg[i][j]) if q_meas else math.inf, names(len(tg))[i * 3 + j])
                         for i in range(len(tg)) for j in range(3)))
            self.fault = f"{self.label}: timeout, {worst[1]} off by {worst[0]:.3f} rad"
            self.log.append(self.fault)
        return self.targets()

    def duration_estimate(self):
        return len(self.phases) * self.p["min_phase_s"] + self.p["settle_s"]
