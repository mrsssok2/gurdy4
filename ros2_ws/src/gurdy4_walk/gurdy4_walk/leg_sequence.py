"""One-leg-at-a-time pose change on the ground (flag `leg_step_sequence`, default off).

Why: the first Gazebo claw run (2026-11-27) could not reach the landing pose from stand: all four feet had to slide
outward on the floor at once, and the knees stalled at their rated 0.61 N.m. Here each foot is LIFTED clear while the
other three carry the weight, swung to its target, placed, and only then the next leg moves; a final settle follows.
The servo rating, foot friction and the manager's leg check (tolerance, "all legs at the pose before arming") are
unchanged; the robot backend only reports the pose reached when the whole sequence is done.

Per leg i (order front, back, left, right):
  shift   the feet form a diamond, so with leg i lifted the CoM would sit exactly on the line between its neighbours
          (marginal). Two modes (modes.yaml leg_sequence.mode):
          * "body_shift" (default): all four feet stay PLANTED; inverse kinematics moves the body shift_m away from
            leg i (CoM ~3.3 cm inside the 3-foot support at 4 cm). No planted foot slides, so the hip-yaw servos only
            hold (model: 0.16 N.m worst, 3.9x the X12-508 rating; gurdy4_core/leg_load.py). Each foot is re-placed at
            its target x, y on the floor; a body-height change is done separately with all feet planted
            (_build_body_shift);
          * "support_yaw" (first version): the two neighbour legs yaw support_yaw_rad towards leg i. Their LOADED feet
            slide: hip-yaw torque mu N r = 0.82 N.m worst, over the 0.61 N.m rating (knee trade study). Kept for
            comparison only.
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
DEFAULTS = dict(mode="body_shift", shift_m=0.04, min_shift_m=0.025, adaptive_shift=True, shift_ref="support", reach_tol_m=0.002, lift_rad=0.2, support_yaw_rad=0.25, tol_rad=0.05, min_phase_s=0.3,
                phase_timeout_s=2.0, settle_s=0.5, order=(0, 2, 1, 3), order_lowering=(1, 3, 0, 2))


def names(n_legs=4):
    return [f"{j}_{i}" for i in range(n_legs) for j in JOINTS]


class LegSequence:
    def __init__(self, q_from: list, q_to: list, leg_angles_deg: list, params: dict | None = None, kin=None):
        """q_from / q_to: per leg [hip_yaw, hip_pitch, knee] (4 x 3). kin: gurdy4_core.leg_load.LegKin (foot FK / IK
        in the body frame); needed for mode body_shift."""
        p = {**DEFAULTS, **(params or {})}
        if p["mode"] == "body_shift" and kin is None:
            raise ValueError("body_shift needs leg kinematics (kin=LegKin(model))")
        self.p = p
        n = len(q_to)
        self.cmd = [list(map(float, q)) for q in q_from]
        self.to = [list(map(float, q)) for q in q_to]
        self.phases = []                                   # (label, targets 4 x 3)
        cur = [list(q) for q in self.cmd]
        a = [math.radians(x) for x in leg_angles_deg]
        order = tuple(p["order"])
        self.order = order
        if p["mode"] == "body_shift":
            self._plan_body_shift(kin, order, n, a, p)
            return
        for i in order:
            if p["mode"] == "body_shift":
                sv = [-p["shift_m"] * math.cos(a[i]), -p["shift_m"] * math.sin(a[i]), 0.0]   # body moves away from i
                def moved(qq, sign):
                    return [kin.ik(k, kin.foot(k, qq[k]) - [sign * c for c in sv], qq[k]) for k in range(n)]
                shifted = moved(cur, +1)
                tgt_i = kin.ik(i, kin.foot(i, self.to[i]) - sv, self.to[i])      # target, seen from the shifted body
            else:
                nb = [(i - 1) % n, (i + 1) % n]
                shifted = [list(q) for q in cur]
                for k in nb:
                    d = math.atan2(math.sin(a[i] - a[k]), math.cos(a[i] - a[k]))
                    shifted[k][0] = cur[k][0] + math.copysign(p["support_yaw_rad"], d)
                tgt_i = list(self.to[i])
            self.phases.append((f"leg {i}: shift", shifted))
            lift = [list(q) for q in shifted]
            lift[i] = [shifted[i][0], shifted[i][1] - p["lift_rad"], shifted[i][2] + p["lift_rad"]]
            self.phases.append((f"leg {i}: lift", lift))
            swing = [list(q) for q in lift]
            swing[i] = [tgt_i[0], tgt_i[1] - p["lift_rad"], tgt_i[2] + p["lift_rad"]]
            self.phases.append((f"leg {i}: swing", swing))
            place = [list(q) for q in swing]
            place[i] = list(tgt_i)
            self.phases.append((f"leg {i}: place", place))
            if p["mode"] == "body_shift":
                un = moved(place, -1)                                           # body back; leg i lands on its target
                un[i] = list(self.to[i])
            else:
                un = [list(q) for q in place]
                for k in nb:
                    un[k][0] = cur[k][0]
            self.phases.append((f"leg {i}: unshift", un))
            cur = un
        self._init_run()

    def _plan_body_shift(self, kin, order, n, a, p):
        """Plan from the ACTUAL stance. The configured leg order is kept when it fits the joint limits. Otherwise every
        order is tried and the feasible one with the largest minimum body shift (the most CoM margin), then the fewest
        swaps from the configured order, is used. Vision dev run 2026-11-29 06:28 (INC-2026-11-29-03): a 23 mm re-centre
        left hip yaws at +0.34 / -0.40; in the order 0, 2, 1, 3 the leg-2 shift pushed hip_yaw_1 to 0.648 (limit 0.60)
        even at the 25 mm minimum shift, while 12 of the 24 orders were feasible (e.g. 0, 3, 1, 2 with full 4 cm shifts:
        a pre-yawed side leg is re-placed before leg 2). Joint limits, min_shift_m and one-foot-up are unchanged."""
        import itertools

        def attempt(o):
            self.phases = []
            self.infeasible = False
            self._build_body_shift(kin, o, n, a, p)
            self._init_run()
            self._check_limits(kin)
            return (not self.fault, list(self.phases), dict(self.shifts), self.fault)

        base = tuple(order)
        ok, ph, sh, fault = attempt(base)
        self.order_searched = False
        if ok or not p.get("order_search", True):
            self.order = base
            return
        best = None
        for o in itertools.permutations(range(n)):
            if o == base:
                continue
            ok2, ph2, sh2, _ = attempt(o)
            if not ok2:
                continue
            swaps = sum(1 for x in range(n) for y in range(x + 1, n) if (o.index(base[x]) > o.index(base[y])))
            score = (min(sh2.values()), -swaps)
            if best is None or score > best[0]:
                best = (score, o, ph2, sh2)
        self.order_searched = True
        if best is None:                             # nothing fits: keep the configured order's plan and its fault
            attempt(base)
            self.order = base
            return
        _, o, ph2, sh2 = best
        self.phases, self.shifts, self.order = ph2, sh2, o
        self.infeasible = False
        self._init_run()
        self.log.append(f"leg order {list(o)} (configured {list(base)}: {fault})")

    def _init_run(self):
        self.k = 0
        self.t_phase = 0.0
        self.settle_t = 0.0
        self.done = False
        self.fault = ""
        self.log: list = []

    def _build_body_shift(self, kin, order, n, a, p):
        """Feet planted except the one being moved; no planted foot ever slides:
        1. if the target body is HIGHER: raise the body first (all feet planted, IK in height steps);
        2. per leg: body shift away from it (IK) -> lift -> swing to its TARGET foot x, y at the current floor height ->
           place -> shift back;
        3. if the target body is LOWER: lower the body last (all feet planted, IK in height steps).
        Re-placing the feet at the higher of the two heights keeps every body shift with the claw's fingertips high
        (an object between the open fingers is never swept). First version placed each leg at its target JOINTS
        while the others held the old height: in land -> crouch the placed feet hung above the floor (2 legs carrying)
        and the side-leg shifts swept a finger 26 mm into the box (Gazebo claw run 2026-11-27 13:41)."""
        import numpy as np
        cur = [list(q) for q in self.cmd]
        feet = [np.asarray(kin.foot(i, cur[i])) for i in range(n)]
        z_from = min(f[2] for f in feet)                    # floor in the body frame (level stance)
        tgt_feet = [np.asarray(kin.foot(i, self.to[i])) for i in range(n)]
        z_to = min(f[2] for f in tgt_feet)
        steps = 4

        tol = p.get("reach_tol_m", 0.002)
        self._reach_fault = ""

        def ik(i, target, seed, err):
            """IK that records how far the solution misses its target (err: [worst, foot]). The IK is a best effort and
            never fails by itself; an unreachable target would leave a placed foot hanging or slide a planted one (the
            06:58 stance: leg 0 placed 19 mm above the floor), so a miss over reach_tol_m makes the plan infeasible."""
            q = kin.ik(i, target, seed)
            e = float(np.linalg.norm(np.asarray(kin.foot(i, q)) - np.asarray(target, float)))
            if e > err[0]:
                err[0], err[1] = e, i
            return q

        def height(qq, z0, z1, label):
            out = qq
            for k in range(1, steps + 1):
                dz = (z1 - z0) * k / steps                # floor moves down in the body frame = body rises
                fz = [kin.foot(i, qq[i]) for i in range(n)]
                err = [0.0, -1]
                out = [ik(i, [fz[i][0], fz[i][1], fz[i][2] + dz], out[i], err) for i in range(n)]
                self.phases.append((f"{label} {k}/{steps}", [list(q) for q in out]))
                if err[0] > tol and not self._reach_fault:
                    self._reach_fault = (f"infeasible plan: {label} {k}/{steps}: foot {err[1]} misses its target by "
                                         f"{err[0] * 1000:.1f} mm (out of reach)")
            return out

        if z_to < z_from - 1e-4:                            # target body higher (floor lower in body frame): raise first
            cur = height(cur, z_from, z_to, "raise")
            z_floor = z_to
        else:
            z_floor = z_from
        joints = getattr(getattr(kin, "model", None), "joints", None) or {}

        def inside(groups):
            for _, tg in groups:
                for li, q in enumerate(tg):
                    for j, v in zip(JOINTS, q):
                        jt = joints.get(f"{j}_{li}")
                        if jt is not None and not (jt.lower - 1e-6 <= v <= jt.upper + 1e-6):
                            return False
            return True

        def shift_vec(i, cur, shift):
            """Body displacement for lifting leg i. shift_ref "body" (first version): shift away from leg i measured
            from the CURRENT body. After a large claw re-centre the body already sits off-centre over its feet (Gazebo
            vision run 2026-11-29 06:58: 34.5 mm + 4.3 deg), so that shift stacked on the offset and every leg order
            ran a hip yaw past its limit (INC-2026-11-29-03). shift_ref "support" (default): the body goes shift away
            from the line through leg i's two PLANTED neighbour feet (the edge it would tip over), i.e. the CoM margin
            itself, from wherever the feet actually are. In a symmetric stance both are the same vector."""
            ux, uy = math.cos(a[i]), math.sin(a[i])
            if p.get("shift_ref", "support") != "support" or n != 4:
                return [-shift * ux, -shift * uy, 0.0]
            fl, fr = (kin.foot((i - 1) % n, cur[(i - 1) % n]), kin.foot((i + 1) % n, cur[(i + 1) % n]))
            mx, my = (fl[0] + fr[0]) / 2, (fl[1] + fr[1]) / 2
            ex, ey = fr[0] - fl[0], fr[1] - fl[1]
            L = math.hypot(ex, ey)
            nx, ny = -ey / L, ex / L                        # unit normal of the neighbour edge
            fi = kin.foot(i, cur[i])
            if nx * (fi[0] - mx) + ny * (fi[1] - my) > 0:   # point it away from the lifted foot
                nx, ny = -nx, -ny
            # target: shift inside that edge, level with the edge midpoint's lateral position as in the nominal case
            return [mx + shift * nx, my + shift * ny, 0.0]

        def leg_phases(i, cur, shift):
            sv = shift_vec(i, cur, shift)
            err = [0.0, -1]

            def moved(qq, sign):
                return [ik(k, kin.foot(k, qq[k]) - [sign * c for c in sv], qq[k], err) for k in range(n)]
            out = []
            shifted = moved(cur, +1)
            out.append((f"leg {i}: shift", shifted))
            goal = [tgt_feet[i][0] - sv[0], tgt_feet[i][1] - sv[1], z_floor]   # target x, y on the current floor
            tgt_i = ik(i, goal, shifted[i], err)
            lift = [list(q) for q in shifted]
            lift[i] = [shifted[i][0], shifted[i][1] - p["lift_rad"], shifted[i][2] + p["lift_rad"]]
            out.append((f"leg {i}: lift", lift))
            swing = [list(q) for q in lift]
            swing[i] = [tgt_i[0], tgt_i[1] - p["lift_rad"], tgt_i[2] + p["lift_rad"]]
            out.append((f"leg {i}: swing", swing))
            place = [list(q) for q in swing]
            place[i] = list(tgt_i)
            out.append((f"leg {i}: place", place))
            nxt = moved(place, -1)
            out.append((f"leg {i}: unshift", nxt))
            return out, nxt, err

        self.shifts = {}
        for i in order:
            # adaptive body shift (dev run 2026-11-28 05:47): after the claw re-centre the body already sits ~2 cm over
            # the feet; the full 4 cm shift then needed hip_yaw_1 = 0.605 rad (limit 0.60). Use the largest shift (5 mm
            # steps, >= min_shift_m) whose phases stay inside the joint limits; none -> the full shift, so
            # _check_limits faults with the reason.
            cands = [p["shift_m"]]
            if p.get("adaptive_shift", True):
                sh = p["shift_m"] - 0.005
                while sh >= p.get("min_shift_m", 0.025) - 1e-9:
                    cands.append(round(sh, 4))
                    sh -= 0.005
            chosen = None
            for sh in cands:
                ph, nxt, err = leg_phases(i, cur, sh)
                if (not joints or inside(ph)) and err[0] <= tol:
                    chosen = (sh, ph, nxt)
                    break
            if chosen is None:
                ph, nxt, err = leg_phases(i, cur, p["shift_m"])
                chosen = (p["shift_m"], ph, nxt)
                if err[0] > tol and not self._reach_fault:
                    self._reach_fault = (f"infeasible plan: leg {i}: foot {err[1]} misses its target by "
                                         f"{err[0] * 1000:.1f} mm (out of reach)")
            self.shifts[i] = chosen[0]
            self.phases += chosen[1]
            cur = chosen[2]
        if z_to > z_from + 1e-4:                            # target body lower: lower last
            cur = height(cur, z_floor, z_to, "lower")
        self.phases[-1] = (self.phases[-1][0], [list(q) for q in self.to])   # end exactly on the target joints

    def _check_limits(self, kin):
        """Fault at once if any planned target is outside a joint's limits (URDF). Gazebo claw run 2026-11-28 04:12: a
        stand sequence re-planned from a mid-sequence state (one foot up, body shifted) asked for knee_0 -1.49 rad
        (limit -1.2) and hip yaws +-0.68 (limit 0.6); the joints sat at their limits for 21 s until the timeout."""
        joints = getattr(getattr(kin, "model", None), "joints", None)
        if not joints:
            return
        for label, tg in self.phases:
            for i, q in enumerate(tg):
                for j, v in zip(JOINTS, q):
                    jt = joints.get(f"{j}_{i}")
                    if jt is not None and not (jt.lower - 1e-6 <= v <= jt.upper + 1e-6):
                        self.fault = (f"infeasible plan: {label} needs {j}_{i} = {v:.3f} rad, outside its joint limit "
                                      f"[{jt.lower:.2f}, {jt.upper:.2f}]")
                        self.infeasible = True
                        self.log.append(self.fault)
                        return
        if getattr(self, "_reach_fault", ""):                  # every joint inside its limits, but a foot misses
            self.fault = self._reach_fault
            self.infeasible = True
            self.log.append(self.fault)

    @property
    def label(self):
        return "settle" if self.k >= len(self.phases) else self.phases[self.k][0]

    def targets(self):
        if getattr(self, "infeasible", False):
            return self.cmd                          # hold the start pose: never command unreachable targets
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
