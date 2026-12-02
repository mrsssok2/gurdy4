"""Evaluate Gurdy 4.0 walking checkpoints (deterministic policy, no observation noise, fixed commands).

    python3 rl/eval.py --run walk_v1 --pick                 # quick score of every checkpoint -> picks the best
    python3 rl/eval.py --run walk_v1 --ckpt <zip> --gif     # full evaluation + GIF

Metrics per scenario (fixed command, the robot is reset after a fall and the clock keeps running):
  mean body-frame velocity after the first 2 s (vs the command), falls per minute, max |actuator torque| /
  rating per joint type (hip yaw 0.61, hip pitch 2.16, knee 2.16 N.m), mean foot slip of stance feet.
Writes rl/runs/<run>/eval.json, eval.md and (with --gif) walk_forward.gif.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

SCENARIOS = [("forward 0.10 m/s", (0.10, 0.0, 0.0), 30.0), ("forward 0.15 m/s", (0.15, 0.0, 0.0), 30.0),
             ("backward 0.10 m/s", (-0.10, 0.0, 0.0), 20.0), ("sideways 0.08 m/s", (0.0, 0.08, 0.0), 20.0),
             ("turn 0.4 rad/s", (0.0, 0.0, 0.4), 20.0), ("stand (zero command)", (0.0, 0.0, 0.0), 20.0)]
JOINT_TYPES = ["hip_yaw", "hip_pitch", "knee"]
REWARD = "v1"                                    # set by load() from the run's config.json
CRAWL = "v1"                                     # crawl preset of v4 / v5 runs (config.json "crawl"; --crawl for --scripted)


def _cfg_of(ckpt):
    cfg = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(ckpt))), "config.json")
    return json.load(open(cfg)) if os.path.exists(cfg) else {}


def _reward_of(ckpt):
    global CRAWL
    c = _cfg_of(ckpt)
    CRAWL = c.get("crawl", "v1")
    return c.get("reward", "v1")


class ExportedPolicy:
    """An exported policy (rl/policy_export.py) behind SB3's predict() interface: raw observations in (the observation
    normalisation is part of the export), no SB3 / torch / numpy pickles. The only way Colab-trained policies are
    evaluated (their SB3 .zip / .pkl need numpy 2)."""

    def __init__(self, export_dir):
        from policy_runtime import Policy
        self.p = Policy(export_dir)

    def predict(self, obs, deterministic=True):
        return np.asarray([self.p.act([float(v) for v in o]) for o in obs]), None


def load(ckpt):
    global REWARD, CRAWL
    if os.path.isdir(ckpt) and os.path.exists(os.path.join(ckpt, "policy.json")):
        pol = ExportedPolicy(ckpt)
        REWARD, CRAWL = pol.p.meta.get("reward", "v5"), pol.p.meta.get("crawl", "v1")
        return pol, None                                 # no VecNormalize: folded into the export
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from walk_env import WalkEnv
    REWARD = _reward_of(ckpt)
    vn = ckpt.replace("ckpt_", "vecnorm_").replace(".zip", ".pkl").replace("final.pkl", "vecnorm_final.pkl")
    if os.path.basename(ckpt) == "final.zip":
        vn = os.path.join(os.path.dirname(ckpt), "vecnorm_final.pkl")
    norm = VecNormalize.load(vn, DummyVecEnv([lambda: WalkEnv(obs_noise=False, reward=REWARD, crawl=CRAWL)]))
    norm.training, norm.norm_reward = False, False
    return PPO.load(ckpt, device="cpu"), norm


def run(model, norm, cmd, seconds, frames=None, seed=0):
    from walk_env import WalkEnv
    env = WalkEnv(obs_noise=False, render=frames is not None, reward=REWARD, crawl=CRAWL)
    obs, _ = env.reset(seed=seed, options={"command": cmd})
    n = int(seconds / env.dt)
    vel, falls, slip, ratio = [], 0, [], np.zeros(12)
    since_reset, over90, nsamp = 0, 0, 0
    verr, werr, tmean = [], [], []
    for k in range(n):
        if model is None:                            # scripted gait alone (v4 env, zero residual)
            a = np.zeros((1, 12))
        else:
            a, _ = model.predict(norm.normalize_obs(obs[None]) if norm is not None else obs[None], deterministic=True)
        env.max_ratio[:] = 0.0                       # per-step peak (the env keeps a running max)
        obs, r, term, trunc, info = env.step(a[0])
        since_reset += 1
        if since_reset * env.dt > 1.0:               # skip the settle after a reset (drop from 0.16 m)
            ratio = np.maximum(ratio, info["max_torque_ratio"])
            over90 += int(np.any(info["max_torque_ratio"] > 0.9))
            nsamp += 1
            verr.append(float(np.linalg.norm(info["v_body"][:2] - np.asarray(cmd[:2]))))
            werr.append(abs(float(info["wz"]) - cmd[2]))
            rr = info["max_torque_ratio"]
            tmean.append([rr[i::3].mean() for i in range(3)])
        if k * env.dt >= 2.0:
            vel.append([info["v_body"][0], info["v_body"][1], info["wz"]])
        if frames is not None and k % 3 == 0:
            frames.append(env.render_views())             # current view | low side view (legs under the rotors)
        if term:
            falls += 1
            obs, _ = env.reset(seed=seed + 1 + falls, options={"command": cmd})
            since_reset = 0
        elif trunc:
            obs, _ = env.reset(seed=seed + 100 + k, options={"command": cmd})   # episode cap: keep walking
    v = np.mean(vel, axis=0) if vel else np.zeros(3)
    # tracking error of the velocity averaged over each gait cycle (0.8 s = 40 steps): a velocity command is a mean
    # velocity; the per-step error mostly measures the stride's own surges (scripted crawl: ~0.3 m/s per step)
    W_ = 40
    win = [np.mean(vel[i:i + W_], axis=0) for i in range(0, len(vel) - W_ + 1, W_)] if len(vel) >= W_ else []
    cyc_v = float(np.mean([np.linalg.norm(w_[:2] - np.asarray(cmd[:2])) for w_ in win])) if win else float("nan")
    cyc_w = float(np.mean([abs(w_[2] - cmd[2]) for w_ in win])) if win else float("nan")
    per_type = {t: float(ratio[i::3].max()) for i, t in enumerate(JOINT_TYPES)}
    return {"command": list(cmd), "seconds": seconds, "mean_vx": float(v[0]), "mean_vy": float(v[1]),
            "mean_wz": float(v[2]), "falls": falls, "falls_per_min": falls / (seconds / 60.0),
            "max_torque_over_rating": per_type, "share_steps_any_joint_over_90pct": over90 / max(1, nsamp),
            "v_err_cycle_mps": cyc_v, "wz_err_cycle_rps": cyc_w,
            "v_err_mps": float(np.mean(verr)) if verr else float("nan"),
            "wz_err_rps": float(np.mean(werr)) if werr else float("nan"),
            "torque_mean_pct": {t: float(np.mean(tmean, axis=0)[i] * 100) if tmean else float("nan")
                                for i, t in enumerate(JOINT_TYPES)}}


def score(res):
    """Quick checkpoint score: forward 0.10 tracking + no falls."""
    f = res
    return -abs(f["mean_vx"] - 0.10) * 10 - f["falls_per_min"] - abs(f["mean_vy"]) * 5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--pick", action="store_true")
    ap.add_argument("--exports", action="store_true",
                    help="with --pick: choose among RUN/export/ckpt_*/ (numpy-free exports), never the SB3 .zip files")
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--scripted", action="store_true", help="scripted crawl alone (zero residual), out: runs/scripted_crawl[_<crawl>]")
    ap.add_argument("--crawl", default="v1", help="crawl preset for --scripted (v1 | gentle | gentle25)")
    ap.add_argument("--grid", default=None, help="re-scoped DEV eval (rl/dev_eval.py): scenarios inside the crawl grid's capacity")
    a = ap.parse_args()
    global SCENARIOS
    if a.grid:
        from dev_eval import grid_scenarios
        SCENARIOS = grid_scenarios(json.load(open(a.grid)))
    rd = os.path.join(HERE, "runs", a.run)
    out = {}
    ckpt = a.ckpt
    if a.pick:
        if a.exports:
            cks = sorted(d for d in glob.glob(os.path.join(rd, "export", "ckpt_*")) if os.path.exists(os.path.join(d, "policy.json")))
            assert cks, f"no exports in {rd}/export (rl/policy_export.py --run, in a numpy-2 environment)"
        else:
            cks = sorted(glob.glob(os.path.join(rd, "checkpoints", "ckpt_*.zip")) +
                         glob.glob(os.path.join(rd, "checkpoints", "final.zip")))
        table = []
        for c in cks:
            m, nrm = load(c)
            # fair pick: mean normalised per-cycle tracking error over ALL scenarios (15 s each) + falls
            errs, fpm, per = [], 0.0, {}
            for name, cmd, _ in SCENARIOS:
                r = run(m, nrm, cmd, 15.0)
                nv = max(np.hypot(cmd[0], cmd[1]), 0.05)
                nw = max(abs(cmd[2]), 0.2)
                errs.append(r["v_err_cycle_mps"] / nv + r["wz_err_cycle_rps"] / nw)
                per[name] = errs[-1]
                fpm += r["falls_per_min"]
            sc = -float(np.mean(errs)) - fpm
            table.append((sc, os.path.basename(c), {"mean_norm_err": float(np.mean(errs)), "falls_per_min_sum": fpm,
                                                    "per_scenario": per}))
            print(f"{os.path.basename(c):40s} mean normalised cycle error {np.mean(errs):.3f} falls/min {fpm:.1f}",
                  flush=True)
        table.sort(key=lambda x: -x[0])
        ckpt = os.path.join(rd, "export" if a.exports else "checkpoints", table[0][1])
        out["pick"] = [{"ckpt": t[1], "score": t[0], **t[2]} for t in table]
        print("best:", table[0][1])
    global REWARD, CRAWL
    if a.scripted:
        REWARD, CRAWL, model, nrm = "v4", a.crawl, None, None
        ckpt = "scripted_crawl" if a.crawl == "v1" else f"scripted_crawl_{a.crawl}"
        rd = os.path.join(HERE, "runs", ckpt)
        os.makedirs(rd, exist_ok=True)
    else:
        model, nrm = load(ckpt)
    out["ckpt"] = os.path.basename(ckpt)
    out["scenarios"] = {}
    for name, cmd, sec in SCENARIOS:
        out["scenarios"][name] = run(model, nrm, cmd, sec)
        s = out["scenarios"][name]
        print(f"{name:22s} v ({s['mean_vx']:+.3f}, {s['mean_vy']:+.3f}, {s['mean_wz']:+.3f}) falls/min "
              f"{s['falls_per_min']:.1f} torque/rating {s['max_torque_over_rating']}", flush=True)
    if a.gif:
        import imageio
        frames = []
        run(model, nrm, (0.10, 0.0, 0.0), 8.0, frames=frames)
        imageio.mimsave(os.path.join(rd, "walk_forward.gif"), frames, duration=0.06, loop=0)
        print(f"gif: {len(frames)} frames")
    json.dump(out, open(os.path.join(rd, "eval.json"), "w"), indent=2)
    L = [f"# Gurdy 4.0 walking eval: `{a.run}` / `{out['ckpt']}` (MuJoCo, deterministic, no obs noise)", "",
         "| scenario | command (vx, vy, wz) | mean (vx, vy, wz) | tracking error per gait cycle: |v_xy| m/s, |wz| rad/s | per-step error (stride surges incl.) | falls / min | torque % of rating, mean: yaw, pitch, knee | torque % max | steps with a joint > 90 % |",
         "|---|---|---|---|---|---|---|---|---|"]
    for name, s in out["scenarios"].items():
        t = s["max_torque_over_rating"]
        tm = s["torque_mean_pct"]
        L.append(f"| {name} | {tuple(s['command'])} | ({s['mean_vx']:+.3f}, {s['mean_vy']:+.3f}, {s['mean_wz']:+.3f}) | "
                 f"{s['v_err_cycle_mps']:.3f}, {s['wz_err_cycle_rps']:.3f} | {s['v_err_mps']:.3f}, {s['wz_err_rps']:.3f} | {s['falls_per_min']:.1f} | "
                 f"{tm['hip_yaw']:.0f}, {tm['hip_pitch']:.0f}, {tm['knee']:.0f} | "
                 f"{t['hip_yaw'] * 100:.0f}, {t['hip_pitch'] * 100:.0f}, {t['knee'] * 100:.0f} | "
                 f"{s['share_steps_any_joint_over_90pct'] * 100:.0f} % |")
    open(os.path.join(rd, "eval.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
