"""Gurdy 4.0 walking env (MuJoCo + Gymnasium), modelled on the Gurdy 3.0 approach (read-only reference).

* Model: rl/model/gurdy4.xml (rl/gen_mjcf.py from the current URDF): 1476 g, X15-1809 knees, servo force limits
  hip yaw 0.61 / hip pitch 2.16 / knee 2.16 N.m, rotors and fingers locked.
* Policy 50 Hz, physics 500 Hz (10 substeps). Action: q_ref = q_stance + scale * clip(a, -1, 1).
* Observation (50, all available on the robot): gravity in body, gyro, body velocity (optical flow MTF-01 +
  height; noisy), joint pos - stance, joint vel x 0.1, previous action, command, gait clock (sin, cos).
* Command (vx, vy, wz), resampled every 4 s, 15 % zero. Episode 12 s; fall = tilt > 50 deg, base < 0.08 m,
  or any non-foot geom touching the floor.
* Reward (Gurdy 3.0 structure): tracking exp(...) dominant; small penalties (tilt, bounce, roll/pitch rate, energy,
  torque over 50 % of the rating, action rate, foot slip); touchdown air-time bonus; stand-still at zero command;
  fall -10 terminal; the non-fall sum is clipped at >= 0 so falling early never beats surviving.
"""
from __future__ import annotations

import os

import gymnasium as gym
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "model", "gurdy4.xml")

CMD_LIM = np.array([0.15, 0.10, 0.5])                 # vx, vy (m/s), wz (rad/s); robot.yaml walk 0.1 m/s
SCALE = np.array([0.35, 0.5, 0.5] * 4)                # rad per unit action (yaw, pitch, knee) x 4 legs
W = dict(track=1.5, alive=0.05, fall=-10.0, tilt=-1.0, vz=-1.0, ang_xy=-0.02, energy=-2e-3, torque_over=-0.1,
         action_rate=-0.01, foot_slip=-1.0, air_time=0.5, stand_still=-0.1)
PENALTIES = ("tilt", "vz", "ang_xy", "energy", "torque_over", "torque", "action_rate", "foot_slip")
# reward v2 (2026-11-27, after the 15 / 30 min breakdown of walk_v1: tracking 0.16 of 1.5 per step, torque mean
# 75 % of rating, saturating): separate linear / yaw tracking (partial credit), torque kept <= ~50 % of the rating,
# smaller action scale, 1 s standing warm-up at the start of every episode.
W2 = dict(track_lin=2.0, track_yaw=1.0, alive=0.05, fall=-10.0, tilt=-1.0, vz=-1.0, ang_xy=-0.02, energy=-2e-3,
          torque=-0.3, torque_over=-2.0, action_rate=-0.01, foot_slip=-1.0, air_time=0.5, stand_still=-0.1)
SCALE2 = np.array([0.25, 0.4, 0.4] * 4)
SIGMA_V2, SIGMA_W2, WARMUP_S = 0.07, 0.2, 1.0
# reward v3 (user request after v2 stood still at 15 min): legged_gym-style exponential kernels exp(-err^2 / sigma)
# so standing under a move command earns ~0, a "commanded but still" penalty, feet air time 0.2-0.4 s while moving,
# and commands with a minimum magnitude most of the time. Torque / slip / yaw / upright terms as v2.
W3 = dict(W2, track_lin=2.0, track_yaw=1.0, still=-0.5, air_time=3.0)
SIG_LIN3, SIG_YAW3 = 0.001, 0.02                       # (m/s)^2, (rad/s)^2
# v4 = v3 reward + RESIDUAL action on the scripted crawl (rl/crawl.py): q_ref = crawl(t, cmd) + RES_SCALE * a
RES_SCALE = 0.15


class WalkEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"]}

    def __init__(self, episode_s=12.0, cmd_period_s=4.0, zero_prob=0.15, kappa=0.8, gait_period=0.8,
                 obs_noise=True, render=False, reward="v1", render_size=(360, 480), crawl="v1"):
        self.version = reward
        self.W = {"v2": W2, "v3": W3, "v4": W3, "v5": W3}.get(reward, W)
        if reward == "v6":
            from reward_v6 import W6_EXTRA
            self.W = dict(W3, **W6_EXTRA)
        if reward == "v7":                                # docs/rl_v7_reward.md: beat the crawl on the eval metric
            from reward_v7 import W7
            self.W = dict(W7)
        self.scale = SCALE2 if reward in ("v2", "v3") else SCALE
        if reward in ("v4", "v5", "v6", "v7"):
            self.scale = np.full(12, RES_SCALE)
        self.m = mujoco.MjModel.from_xml_path(MODEL)
        self.d = mujoco.MjData(self.m)
        self.cmd_lim = CMD_LIM
        if reward in ("v4", "v5", "v6", "v7"):
            from crawl import Crawl
            self.crawl = Crawl(self.m, preset=crawl)     # "v1" (measured) or "gentle" (flag gentle_crawl)
            gait_period = self.crawl.t_cycle               # the policy's gait clock = the crawl cycle
        if reward == "v6":
            from reward_v6 import cmd_limits
            self.cmd_lim = cmd_limits(self.crawl.speed_capacity())   # commands the base crawl can serve
        if reward == "v7":                                # crawl grid measured by rl/v7_grid.py (env GURDY4_V7_GRID)
            import json
            from reward_v7 import DirectionSampler
            gp = os.environ.get("GURDY4_V7_GRID", os.path.join(os.path.dirname(os.path.abspath(__file__)), "v7_base_grid.json"))
            self.grid = json.load(open(gp))
            self.sampler = DirectionSampler(self.grid["capacity"])
            self.cmd_lim = np.array([max(self.grid["capacity"][k] for k in ("forward", "backward", "left", "right"))] * 2
                                    + [max(self.grid["capacity"]["turn_left"], self.grid["capacity"]["turn_right"])])
        if reward in ("v5", "v6", "v7"):
            from reward_v5 import CycleAverage
            self.cyc = CycleAverage(round(gait_period / (self.m.opt.timestep * 10)))
        m = self.m
        self.n_sub = 10
        self.dt = m.opt.timestep * self.n_sub
        self.max_steps = int(episode_s / self.dt)
        self.cmd_steps = int(cmd_period_s / self.dt)
        self.zero_prob, self.kappa, self.gait_period, self.obs_noise = zero_prob, kappa, gait_period, obs_noise
        self.penalty_scale = 1.0
        self.jid = [m.actuator_trnid[i, 0] for i in range(m.nu)]
        self.qadr = np.array([m.jnt_qposadr[j] for j in self.jid])
        self.vadr = np.array([m.jnt_dofadr[j] for j in self.jid])
        self.lo, self.hi = m.jnt_range[self.jid, 0], m.jnt_range[self.jid, 1]
        self.tau_max = m.actuator_forcerange[:, 1].copy()
        self.q_stance = np.zeros(m.nu)                    # robot.yaml pose "stand"
        self.floor = m.geom("floor").id
        self.feet = np.array([m.geom(f"foot_{i}").id for i in range(4)])
        robot = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_contype[g] == 1]
        self.nonfoot = np.array([g for g in robot if g not in set(self.feet)])
        self.sites = [m.site(f"foot_{i}_site").id for i in range(4)]
        self.gyro = m.sensor("gyro").adr[0]
        self.action_space = gym.spaces.Box(-1.0, 1.0, (m.nu,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (50,), np.float32)
        self._v6 = np.zeros(6)
        self.renderer = mujoco.Renderer(m, *render_size) if render else None

    # ---------------------------------------------------------------- helpers
    def _rot(self):
        return self.d.xmat[1].reshape(3, 3)

    def _contacts(self):
        d = self.d
        c = np.zeros(4, bool)
        bad = False
        for k in range(d.ncon):
            g1, g2 = d.contact.geom[k]
            o = g2 if g1 == self.floor else (g1 if g2 == self.floor else -1)
            if o < 0:
                continue
            hit = np.where(self.feet == o)[0]
            if len(hit):
                c[hit[0]] = True
            elif o in self.nonfoot:
                bad = True
        return c, bad

    def _foot_vel(self):
        out = np.empty((4, 2))
        for i, s in enumerate(self.sites):
            mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_SITE, s, self._v6, 0)
            out[i] = self._v6[3:5]
        return out

    def _sample_cmd(self):
        r = self.np_random
        if self.version == "v7":
            self.sampler.rng = r                          # the env's seeded generator
            if hasattr(self, "cyc"):
                self.cyc.reset()                          # score a full cycle of the NEW command only
            return self.sampler.sample()[1]
        if self.version in ("v3", "v4", "v5", "v6"):
            if r.random() < self.zero_prob:
                return np.zeros(3)
            c = np.zeros(3)
            if r.random() < 0.5:                          # axis-aligned, >= 50 % of the limit
                ax = int(r.integers(3))
                c[ax] = r.choice([-1, 1]) * r.uniform(0.5, 1.0) * self.cmd_lim[ax]
            else:                                         # mixed, the largest component >= 50 % of its limit
                c = r.uniform(-1, 1, 3) * self.cmd_lim
                k = int(np.argmax(np.abs(c) / self.cmd_lim))
                c[k] = np.sign(c[k] or 1.0) * max(abs(c[k]), 0.5 * self.cmd_lim[k])
            return c
        if r.random() < self.zero_prob:
            return np.zeros(3)
        if r.random() < 0.4:                              # axis-aligned (forward / side / turn) commands
            c = np.zeros(3)
            ax = int(r.integers(3))
            c[ax] = r.choice([-1, 1]) * r.uniform(0.3, 1.0) * CMD_LIM[ax]
            return c
        return r.uniform(-1, 1, 3) * CMD_LIM

    def _obs(self):
        d = self.d
        R = self._rot()
        g = R.T @ np.array([0, 0, -1.0])
        gyro = d.sensordata[self.gyro:self.gyro + 3].copy()
        v = R.T @ d.qvel[0:3]
        q = d.qpos[self.qadr] - self.q_stance
        qd = d.qvel[self.vadr] * 0.1
        if self.obs_noise:
            r = self.np_random
            g = g + r.normal(0, 0.02, 3)
            gyro += r.normal(0, 0.05, 3)
            v = v + r.normal(0, 0.02, 3)
            q = q + r.normal(0, 0.01, len(q))
            qd = qd + r.normal(0, 0.05, len(qd))
        ph = 2 * np.pi * (self.steps * self.dt / self.gait_period)
        cmd = self.cmd if (self.version not in ("v2", "v3", "v4", "v5", "v6") or self.steps * self.dt > WARMUP_S) else np.zeros(3)
        return np.concatenate([g, gyro, v, q, qd, self.prev_a, cmd / CMD_LIM, [np.sin(ph), np.cos(ph)]]).astype(np.float32)

    # ---------------------------------------------------------------- gym
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[2] = 0.16
        d.qpos[self.qadr] = self.q_stance + self.np_random.uniform(-0.05, 0.05, m.nu)
        d.ctrl[:] = self.q_stance
        mujoco.mj_forward(m, d)
        self.steps = 0
        self.prev_a = np.zeros(m.nu)
        self.track = np.zeros(3)
        self.air = np.zeros(4)
        self.prev_c = np.ones(4, bool)
        fixed = (options or {}).get("command")
        self.fixed = fixed is not None
        self.cmd = np.asarray(fixed, float) if self.fixed else self._sample_cmd()
        self.max_ratio = np.zeros(m.nu)
        if self.version in ("v4", "v5", "v6", "v7"):
            self.crawl.q_prev[:] = 0.0
        if self.version in ("v5", "v6", "v7"):
            self.cyc.reset()
        return self._obs(), {"command": self.cmd.copy()}

    def step(self, action):
        m, d = self.m, self.d
        a = np.clip(np.asarray(action, float), -1, 1)
        if self.version in ("v4", "v5", "v6", "v7"):
            t = self.steps * self.dt
            ceff = self.cmd if t > WARMUP_S else np.zeros(3)
            base = self.crawl.q(t, ceff)
            if self.version == "v7":
                from reward_v7 import mask_residual
                a = mask_residual(a, ceff)                # standing IS the scripted crawl
        else:
            base = self.q_stance
        d.ctrl[:] = np.clip(base + self.scale * a, self.lo, self.hi)
        energy, over, tsq, hinge = 0.0, 0.0, 0.0, 0.0
        step_max = np.zeros(m.nu)
        for _ in range(self.n_sub):
            mujoco.mj_step(m, d)
            tau = d.actuator_force
            energy += float(np.sum(np.abs(tau * d.qvel[self.vadr]))) / self.n_sub
            ratio = np.abs(tau) / self.tau_max
            self.max_ratio = np.maximum(self.max_ratio, ratio)
            if self.version in ("v2", "v3", "v4", "v5", "v6"):
                over += float(np.mean(np.maximum(0.0, ratio - 0.5) ** 2)) / self.n_sub
                tsq += float(np.mean(ratio ** 2)) / self.n_sub
                if self.version in ("v6", "v7"):
                    from reward_v6 import torque_hinge
                    hinge += torque_hinge(ratio) / self.n_sub
                    step_max = np.maximum(step_max, ratio)
            else:
                over += float(np.sum(np.maximum(0.0, ratio - 0.5) ** 2)) / self.n_sub
        self.steps += 1
        R = self._rot()
        v = R.T @ d.qvel[0:3]
        w = d.qvel[3:6]
        g = R.T @ np.array([0, 0, -1.0])
        self.track += (np.array([v[0], v[1], w[2]]) - self.track) * min(1.0, self.dt / 0.2)
        c, bad = self._contacts()
        tilt = np.degrees(np.arccos(np.clip(-g[2], -1, 1)))
        fallen = bool(bad or tilt > 50 or d.qpos[2] < 0.08)
        cv = self.cmd if self.steps * self.dt > (WARMUP_S if self.version in ("v2", "v3", "v4", "v5", "v6", "v7") else 0.0) else np.zeros(3)
        moving = bool(np.any(np.abs(cv) > 1e-6))
        s_v = max(self.kappa * np.linalg.norm(cv[:2]), 0.03)
        s_w = max(self.kappa * abs(cv[2]), 0.1)
        track = np.exp(-np.sum((self.track[:2] - cv[:2]) ** 2) / s_v ** 2 - (self.track[2] - cv[2]) ** 2 / s_w ** 2)
        td = c & ~self.prev_c
        if self.version in ("v3", "v4", "v5", "v6"):            # swing of 0.2-0.4 s rewarded, shorter penalised
            air_bonus = float(np.sum(np.minimum(self.air[td] + self.dt, 0.4) - 0.2))
        else:
            air_bonus = float(np.sum(self.air[td] + self.dt - 0.15))
        self.air[~c] += self.dt
        self.air[c] = 0.0
        self.prev_c = c
        fv = self._foot_vel()
        terms = dict(
            track=track, alive=1.0, fall=float(fallen), tilt=g[0] ** 2 + g[1] ** 2, vz=v[2] ** 2,
            ang_xy=w[0] ** 2 + w[1] ** 2, energy=energy, torque_over=over,
            action_rate=float(np.sum((a - self.prev_a) ** 2)),
            foot_slip=float(np.sum(np.sum(fv ** 2, axis=1)[c])),
            air_time=air_bonus if moving else 0.0,
            stand_still=0.0 if moving else float(np.sum(np.abs(d.qpos[self.qadr] - self.q_stance))))
        if self.version == "v7":
            from reward_v7 import base_err_lookup, beat_base, norm_cycle_error, peak_graded, residual_cost, step_reward
            cm = self.cyc.push([v[0], v[1], w[2]])
            t7 = {"torque_hinge": hinge, "peak_graded": peak_graded(step_max), "residual_cost": residual_cost(a),
                  "fall": float(fallen)}
            cycle_err = None
            if self.cyc.full:                             # a full gait cycle of the current command
                cycle_err = norm_cycle_error(cm, cv)
                t7["beat_base"] = beat_base(cycle_err, base_err_lookup(self.grid, cv))
            self.prev_a = a
            if not self.fixed and self.steps % self.cmd_steps == 0:
                self.cmd = self._sample_cmd()
            trunc = self.steps >= self.max_steps
            info = {"terms": {k: self.W[k] * float(t7.get(k, 0.0)) for k in self.W}, "v_body": v, "wz": w[2],
                    "contacts": c, "max_torque_ratio": self.max_ratio.copy(), "track": track, "fallen": fallen,
                    "cycle_err": cycle_err}               # raw, unclipped: rl/v7_grid.py measures the baseline with it
            return self._obs(), step_reward(t7), fallen, trunc, info
        if self.version == "v6":
            from reward_v6 import fidget, peak90, tracking_terms6
            del terms["track"]
            cm = self.cyc.push([v[0], v[1], w[2]])
            terms["track_lin"], terms["track_yaw"], terms["still"] = tracking_terms6(cm, cv, self.cmd_lim)
            terms["torque"] = tsq
            terms["torque_hinge"] = hinge
            terms["peak90"] = peak90(step_max)
            terms["fidget"] = fidget(a, moving)
        elif self.version == "v5":
            from reward_v5 import tracking_terms
            del terms["track"]
            cm = self.cyc.push([v[0], v[1], w[2]])     # velocity averaged over the last gait cycle
            terms["track_lin"], terms["track_yaw"], terms["still"] = tracking_terms(cm, cv)
            terms["torque"] = tsq
        elif self.version in ("v3", "v4"):
            del terms["track"]
            terms["track_lin"] = float(np.exp(-np.sum((self.track[:2] - cv[:2]) ** 2) / SIG_LIN3))
            terms["track_yaw"] = float(np.exp(-(self.track[2] - cv[2]) ** 2 / SIG_YAW3))
            terms["torque"] = tsq
            lin_still = np.linalg.norm(cv[:2]) > 0.05 and np.linalg.norm(self.track[:2]) < 0.02
            yaw_still = abs(cv[2]) > 0.15 and abs(self.track[2]) < 0.05
            terms["still"] = float(lin_still or yaw_still)
        elif self.version == "v2":
            del terms["track"]
            terms["track_lin"] = float(np.exp(-np.sum((self.track[:2] - cv[:2]) ** 2) / SIGMA_V2 ** 2))
            terms["track_yaw"] = float(np.exp(-(self.track[2] - cv[2]) ** 2 / SIGMA_W2 ** 2))
            terms["torque"] = tsq
        wt = {k: self.W[k] * v_ * (self.penalty_scale if k in PENALTIES else 1.0) for k, v_ in terms.items()}
        body = sum(v_ for k, v_ in wt.items() if k != "fall")
        reward = max(0.0, body) + wt["fall"]
        self.prev_a = a
        if not self.fixed and self.steps % self.cmd_steps == 0:
            self.cmd = self._sample_cmd()
        trunc = self.steps >= self.max_steps
        info = {"terms": wt, "v_body": v, "wz": w[2], "contacts": c, "max_torque_ratio": self.max_ratio.copy(),
                "track": track, "fallen": fallen}
        return self._obs(), float(reward), fallen, trunc, info

    VIEWS = {"iso": dict(distance=0.9, azimuth=135, elevation=-25, dz=0.0),
             # low side view: beside the robot (walking direction x), level with the legs, under the rotor guards
             "side": dict(distance=0.75, azimuth=90, elevation=-3, dz=-0.07)}

    def render(self, view="iso"):
        r = self.renderer
        v = self.VIEWS[view]
        cam = mujoco.MjvCamera()
        cam.lookat[:] = self.d.qpos[0:3] + np.array([0.0, 0.0, v["dz"]])
        cam.distance, cam.azimuth, cam.elevation = v["distance"], v["azimuth"], v["elevation"]
        r.update_scene(self.d, cam)
        return r.render()

    def render_views(self, views=("iso", "side")):
        return np.hstack([self.render(v) for v in views])
