"""Reward broken down by term for each checkpoint: the same seeded random commands, deterministic policy,
penalty scale 1.0 (comparable across checkpoints), observation noise on (as in training).

    python3 rl/breakdown.py --run walk_v1 [--episodes 12]

Groups: tracking | alive | upright (tilt, vz, ang_xy) | effort (energy, torque) | slip (foot_slip) | other
(action rate, air time, stand still) | fall. Also the tracking error (|v_xy - c_xy|, |wz - c_wz|) and the torque in
% of each servo's rating (mean, max), measured after the first second of each episode.
"""
import argparse
import glob
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

GROUPS = {"tracking": ("track", "track_lin", "track_yaw"), "alive": ("alive",), "upright": ("tilt", "vz", "ang_xy"),
          "effort": ("energy", "torque_over", "torque"), "slip": ("foot_slip",),
          "other": ("action_rate", "air_time", "stand_still", "yaw_drift"), "fall": ("fall",)}


def evaluate(ckpt, episodes=12, seed=500):
    import eval as E
    from walk_env import WalkEnv
    model, norm = E.load(ckpt)
    env = WalkEnv(obs_noise=True, reward=E.REWARD)
    env.penalty_scale = 1.0
    acc = {g: 0.0 for g in GROUPS}
    n = 0
    ev, ew, tq, tqmax, falls = [], [], [], np.zeros(3), 0
    for ep in range(episodes):
        obs, _ = env.reset(seed=seed + ep)
        k = 0
        while True:
            a, _ = model.predict(norm.normalize_obs(obs[None]), deterministic=True)
            env.max_ratio[:] = 0.0
            cmd = env.cmd.copy()
            obs, r, term, trunc, info = env.step(a[0])
            k += 1
            for g, keys in GROUPS.items():
                acc[g] += sum(info["terms"].get(t, 0.0) for t in keys)
            n += 1
            if k * env.dt > 1.0:
                ev.append(np.linalg.norm(info["v_body"][:2] - cmd[:2]))
                ew.append(abs(info["wz"] - cmd[2]))
                rr = info["max_torque_ratio"]
                tq.append([rr[i::3].mean() for i in range(3)])
                tqmax = np.maximum(tqmax, [rr[i::3].max() for i in range(3)])
            if term or trunc:
                falls += int(term)
                break
    tq = np.array(tq)
    return {"per_step": {g: v / n for g, v in acc.items()}, "v_err": float(np.mean(ev)), "w_err": float(np.mean(ew)),
            "torque_mean_pct": (tq.mean(axis=0) * 100).tolist(), "torque_max_pct": (tqmax * 100).tolist(),
            "falls": falls, "steps": n}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--episodes", type=int, default=12)
    a = ap.parse_args()
    cks = glob.glob(os.path.join(HERE, "runs", a.run, "checkpoints", "ckpt_*.zip"))
    cks.sort(key=lambda c: int(re.search(r"ckpt_(\d+)min", c).group(1)))
    print("| checkpoint | reward/step | tracking | alive | upright | effort | slip | other | fall | |v_xy err| m/s | "
          "|wz err| rad/s | torque mean % (yaw, pitch, knee) | torque max % | falls |")
    print("|" + "---|" * 14)
    for c in cks:
        r = evaluate(c, a.episodes)
        p = r["per_step"]
        tot = sum(p.values())
        print(f"| {os.path.basename(c)} | {tot:+.3f} | {p['tracking']:+.3f} | {p['alive']:+.3f} | {p['upright']:+.3f} | "
              f"{p['effort']:+.3f} | {p['slip']:+.3f} | {p['other']:+.3f} | {p['fall']:+.3f} | {r['v_err']:.3f} | "
              f"{r['w_err']:.3f} | {', '.join(f'{x:.0f}' for x in r['torque_mean_pct'])} | "
              f"{', '.join(f'{x:.0f}' for x in r['torque_max_pct'])} | {r['falls']} |", flush=True)


if __name__ == "__main__":
    main()
