"""PPO (Stable-Baselines3, CPU) for the Gurdy 4.0 walking env. Runs in the gurdy2/rl:cpu image (read-only use).

    python3 rl/train.py --name walk_v1 --deadline <unix time>      # stops itself at the deadline
    python3 rl/train.py --name smoke --minutes 5

Run dir rl/runs/<name>/: progress.csv (every update), checkpoints/ckpt_<min>min_<steps>.zip + vecnorm_*.pkl every
--ckpt-min minutes (default 15) and at the end (final.zip / vecnorm_final.pkl).
Penalty curriculum: penalty_scale 0.1 -> 1.0 over the first 4 M steps (Gurdy 3.0: noise-driven penalties early on
made falling beat surviving).
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def make_env(rank, reward="v1"):
    def _f():
        from stable_baselines3.common.monitor import Monitor
        from walk_env import WalkEnv
        e = Monitor(WalkEnv(reward=reward))
        e.reset(seed=1000 + rank)
        return e
    return _f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--minutes", type=float, default=None)
    ap.add_argument("--deadline", type=float, default=None, help="unix time to stop at")
    ap.add_argument("--envs", type=int, default=10)
    ap.add_argument("--ckpt-min", type=float, default=15.0)
    ap.add_argument("--reward", default="v1", choices=["v1", "v2", "v3", "v4", "v5"])
    a = ap.parse_args()
    import torch
    torch.set_num_threads(2)
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

    run = os.path.join(HERE, "runs", a.name)
    ck = os.path.join(run, "checkpoints")
    os.makedirs(ck, exist_ok=True)
    import json
    json.dump({"reward": a.reward, "envs": a.envs, "deadline": a.deadline}, open(os.path.join(run, "config.json"), "w"))
    t0 = time.time()
    stop_at = a.deadline if a.deadline else t0 + 60 * (a.minutes or 5)
    venv = VecNormalize(SubprocVecEnv([make_env(i, a.reward) for i in range(a.envs)]), norm_obs=True, norm_reward=True,
                        clip_obs=10.0, gamma=0.99)
    model = PPO("MlpPolicy", venv, n_steps=1024, batch_size=2560, n_epochs=5, learning_rate=3e-4, gamma=0.99,
                gae_lambda=0.95, clip_range=0.2, ent_coef=0.0, vf_coef=0.5, max_grad_norm=1.0, target_kl=0.03,
                policy_kwargs=dict(net_arch=dict(pi=[256, 256], vf=[256, 256]), log_std_init=-1.3), verbose=0,
                seed=0, device="cpu")

    class CB(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_ck = t0 + 60 * a.ckpt_min
            self.f = open(os.path.join(run, "progress.csv"), "w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(["minutes", "steps", "sps", "ep_rew_mean", "ep_len_mean_s", "penalty_scale", "terms_per_step"])
            self.tacc, self.tn = {}, 0

        def _on_rollout_start(self):
            ps = min(1.0, 0.1 + 0.9 * self.num_timesteps / 4e6)
            self.training_env.env_method("__setattr__", "penalty_scale", ps)
            self.ps = ps

        def _on_rollout_end(self):
            buf = self.model.ep_info_buffer
            rew = np.mean([e["r"] for e in buf]) if buf else float("nan")
            ln = np.mean([e["l"] for e in buf]) * 0.02 if buf else float("nan")
            el = time.time() - t0
            terms = {k: round(v / max(1, self.tn), 4) for k, v in self.tacc.items()}
            self.w.writerow([round(el / 60, 2), self.num_timesteps, round(self.num_timesteps / el), round(rew, 3),
                             round(ln, 2), round(getattr(self, "ps", 1.0), 3), json.dumps(terms)])
            self.tacc, self.tn = {}, 0
            self.f.flush()
            print(f"[{el / 60:6.1f} min] {self.num_timesteps:>10d} steps  {self.num_timesteps / el:6.0f} sps  "
                  f"ep_rew {rew:8.2f}  ep_len {ln:5.2f} s", flush=True)
            if time.time() >= self.next_ck:
                tag = f"{int(el // 60)}min_{self.num_timesteps}"
                self.model.save(os.path.join(ck, f"ckpt_{tag}.zip"))
                venv.save(os.path.join(ck, f"vecnorm_{tag}.pkl"))
                print(f"checkpoint {tag}", flush=True)
                self.next_ck += 60 * a.ckpt_min

        def _on_step(self):
            for inf in self.locals.get("infos", []):
                for k, v in inf.get("terms", {}).items():
                    self.tacc[k] = self.tacc.get(k, 0.0) + float(v)
                self.tn += 1
            return time.time() < stop_at

    try:
        model.learn(total_timesteps=10 ** 9, callback=CB())
    finally:
        model.save(os.path.join(ck, "final.zip"))
        venv.save(os.path.join(ck, "vecnorm_final.pkl"))
        print(f"saved final after {model.num_timesteps} steps, {(time.time() - t0) / 60:.1f} min", flush=True)
        venv.close()


if __name__ == "__main__":
    main()
