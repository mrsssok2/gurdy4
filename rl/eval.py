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


def load(ckpt):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from walk_env import WalkEnv
    vn = ckpt.replace("ckpt_", "vecnorm_").replace(".zip", ".pkl").replace("final.pkl", "vecnorm_final.pkl")
    if os.path.basename(ckpt) == "final.zip":
        vn = os.path.join(os.path.dirname(ckpt), "vecnorm_final.pkl")
    norm = VecNormalize.load(vn, DummyVecEnv([lambda: WalkEnv(obs_noise=False)]))
    norm.training, norm.norm_reward = False, False
    return PPO.load(ckpt, device="cpu"), norm


def run(model, norm, cmd, seconds, frames=None, seed=0):
    from walk_env import WalkEnv
    env = WalkEnv(obs_noise=False, render=frames is not None)
    obs, _ = env.reset(seed=seed, options={"command": cmd})
    n = int(seconds / env.dt)
    vel, falls, slip, ratio = [], 0, [], np.zeros(12)
    for k in range(n):
        a, _ = model.predict(norm.normalize_obs(obs[None]), deterministic=True)
        obs, r, term, trunc, info = env.step(a[0])
        ratio = np.maximum(ratio, info["max_torque_ratio"])
        if k * env.dt >= 2.0:
            vel.append([info["v_body"][0], info["v_body"][1], info["wz"]])
        if frames is not None and k % 3 == 0:
            frames.append(env.render())
        if term:
            falls += 1
            obs, _ = env.reset(seed=seed + 1 + falls, options={"command": cmd})
        elif trunc:
            obs, _ = env.reset(seed=seed + 100 + k, options={"command": cmd})   # episode cap: keep walking
    v = np.mean(vel, axis=0) if vel else np.zeros(3)
    per_type = {t: float(ratio[i::3].max()) for i, t in enumerate(JOINT_TYPES)}
    return {"command": list(cmd), "seconds": seconds, "mean_vx": float(v[0]), "mean_vy": float(v[1]),
            "mean_wz": float(v[2]), "falls": falls, "falls_per_min": falls / (seconds / 60.0),
            "max_torque_over_rating": per_type}


def score(res):
    """Quick checkpoint score: forward 0.10 tracking + no falls."""
    f = res
    return -abs(f["mean_vx"] - 0.10) * 10 - f["falls_per_min"] - abs(f["mean_vy"]) * 5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--pick", action="store_true")
    ap.add_argument("--gif", action="store_true")
    a = ap.parse_args()
    rd = os.path.join(HERE, "runs", a.run)
    out = {}
    ckpt = a.ckpt
    if a.pick:
        cks = sorted(glob.glob(os.path.join(rd, "checkpoints", "ckpt_*.zip")) +
                     glob.glob(os.path.join(rd, "checkpoints", "final.zip")))
        table = []
        for c in cks:
            m, nrm = load(c)
            r = run(m, nrm, (0.10, 0.0, 0.0), 20.0)
            table.append((score(r), os.path.basename(c), r))
            print(f"{os.path.basename(c):40s} vx {r['mean_vx']:+.3f} vy {r['mean_vy']:+.3f} falls/min "
                  f"{r['falls_per_min']:.1f} score {score(r):.3f}", flush=True)
        table.sort(key=lambda x: -x[0])
        ckpt = os.path.join(rd, "checkpoints", table[0][1])
        out["pick"] = [{"ckpt": t[1], "score": t[0], "forward_0.10": t[2]} for t in table]
        print("best:", table[0][1])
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
         "| scenario | command (vx, vy, wz) | mean (vx, vy, wz) | falls / min | max torque / rating: yaw, pitch, knee |",
         "|---|---|---|---|---|"]
    for name, s in out["scenarios"].items():
        t = s["max_torque_over_rating"]
        L.append(f"| {name} | {tuple(s['command'])} | ({s['mean_vx']:+.3f}, {s['mean_vy']:+.3f}, {s['mean_wz']:+.3f}) | "
                 f"{s['falls_per_min']:.1f} | {t['hip_yaw']:.2f}, {t['hip_pitch']:.2f}, {t['knee']:.2f} |")
    open(os.path.join(rd, "eval.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
