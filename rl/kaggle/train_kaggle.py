#!/usr/bin/env python3
"""Gurdy 4.0 RL v5 training for a FREE Kaggle or Google Colab notebook (self-contained in the upload bundle; no secrets, no network
beyond the pip install in the notebook).

* Reward v5 (rl/reward_v5.py + rl/walk_env.py): velocity averaged over each gait cycle, exponential kernels; torque /
  slip / yaw / upright terms of v2 / v3. Action: residual (+-0.15 rad) over the scripted crawl (--crawl gentle | v1).
* Fixed length: --total-steps. Checkpoints every --ckpt-min minutes AND at the end / on SIGTERM / SIGINT (Kaggle stops
  a session at its time limit): checkpoints/latest.zip + vecnorm_latest.pkl + state.json, plus a numbered copy.
* Resume-safe: if OUT/checkpoints/latest.zip exists it continues from there; --resume DIR copies a previous session's
  output (added to the new notebook as an input dataset) into OUT first. The step counter continues (no restart).
* --max-minutes: this session's training budget (free Colab: keep the session under ~4 h). At the budget it saves and
  exits cleanly; the next session resumes. --print-min: a progress line every few minutes (not every rollout).
* --baselines: before training (skipped if OUT/baselines.json already exists, e.g. on a resumed session), measures the scripted crawls (v1, gentle) in MuJoCo (torque % of rating, tracking per
  gait cycle, falls): the torque study's predictions become numbers (docs/gait_torque_study.md).
* PPO with an MLP policy is CPU-bound (MuJoCo stepping); the GPU is not needed (--device cpu is the default).

    python rl/kaggle/train_kaggle.py --smoke                          # 2-3 min: env + short train + resume check
    python rl/kaggle/train_kaggle.py --baselines --total-steps 30000000 --crawl gentle --out /kaggle/working/gurdy4_v5
"""
import argparse
import csv
import glob
import json
import os
import shutil
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RL = os.path.dirname(HERE)
sys.path.insert(0, RL)


def resume_source(out, resume=None):
    """Where to resume from: OUT/checkpoints/latest.zip if present, else a previous output dir (copied into OUT)."""
    ck = os.path.join(out, "checkpoints")
    if os.path.exists(os.path.join(ck, "latest.zip")):
        return os.path.join(ck, "latest.zip")
    if resume:
        cands = glob.glob(os.path.join(resume, "**", "checkpoints", "latest.zip"), recursive=True)
        if cands:
            src = os.path.dirname(os.path.dirname(cands[0]))
            os.makedirs(out, exist_ok=True)
            for name in ("checkpoints", "progress.csv", "state.json", "config.json"):
                p = os.path.join(src, name)
                if os.path.isdir(p):
                    shutil.copytree(p, os.path.join(out, name), dirs_exist_ok=True)
                elif os.path.exists(p):
                    shutil.copy2(p, os.path.join(out, name))
            return os.path.join(ck, "latest.zip")
    return None


def make_env(rank, reward, crawl):
    def _f():
        from stable_baselines3.common.monitor import Monitor
        from walk_env import WalkEnv
        e = Monitor(WalkEnv(reward=reward, crawl=crawl))
        e.reset(seed=1000 + rank)
        return e
    return _f


def baselines(out):
    """Scripted crawls alone (zero residual) in MuJoCo: the real torque numbers for the presets."""
    if os.path.exists(os.path.join(out, "baselines.json")):
        print("baselines: already measured (baselines.json), skipped", flush=True)
        return json.load(open(os.path.join(out, "baselines.json")))
    import eval as E
    res = {}
    for crawl in ("v1", "gentle"):
        E.REWARD, E.CRAWL = "v4", crawl
        res[crawl] = {name: E.run(None, None, cmd, sec) for name, cmd, sec in E.SCENARIOS}
        f = res[crawl]["forward 0.10 m/s"]
        print(f"baseline {crawl}: forward 0.10 -> vx {f['mean_vx']:+.3f}, torque mean % "
              f"{ {k: round(v) for k, v in f['torque_mean_pct'].items()} }, falls/min {f['falls_per_min']:.1f}", flush=True)
    json.dump(res, open(os.path.join(out, "baselines.json"), "w"), indent=1)
    return res


def train(a):
    import numpy as np
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
    torch.set_num_threads(1)
    out = a.out
    ck = os.path.join(out, "checkpoints")
    os.makedirs(ck, exist_ok=True)
    cfg = {"reward": a.reward, "crawl": a.crawl, "envs": a.envs, "total_steps": a.total_steps, "seed": a.seed}
    json.dump(cfg, open(os.path.join(out, "config.json"), "w"), indent=1)
    src = resume_source(out, a.resume)
    venv = SubprocVecEnv([make_env(i, a.reward, a.crawl) for i in range(a.envs)])
    if src:
        venv = VecNormalize.load(os.path.join(ck, "vecnorm_latest.pkl"), venv)
        venv.training = True
        model = PPO.load(src, env=venv, device=a.device)
        print(f"resumed from {src} at {model.num_timesteps} steps", flush=True)
    else:
        venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0, gamma=0.99)
        model = PPO("MlpPolicy", venv, n_steps=1024, batch_size=2560, n_epochs=5, learning_rate=3e-4, gamma=0.99,
                    gae_lambda=0.95, clip_range=0.2, ent_coef=0.0, vf_coef=0.5, max_grad_norm=1.0, target_kl=0.03,
                    policy_kwargs=dict(net_arch=dict(pi=[256, 256], vf=[256, 256]), log_std_init=-1.3), verbose=0,
                    seed=a.seed, device=a.device)
    t0 = time.time()
    done0 = model.num_timesteps

    def save(tag=None):
        model.save(os.path.join(ck, "latest.zip"))
        venv.save(os.path.join(ck, "vecnorm_latest.pkl"))
        if tag:
            shutil.copy2(os.path.join(ck, "latest.zip"), os.path.join(ck, f"ckpt_{tag}.zip"))
            shutil.copy2(os.path.join(ck, "vecnorm_latest.pkl"), os.path.join(ck, f"vecnorm_{tag}.pkl"))
        json.dump({"num_timesteps": int(model.num_timesteps), "wall_s_this_session": round(time.time() - t0),
                   **cfg}, open(os.path.join(out, "state.json"), "w"), indent=1)

    stop = {"flag": False}

    def on_signal(sig, frame):
        stop["flag"] = True                                    # finish the current step, save, exit cleanly

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    new = not os.path.exists(os.path.join(out, "progress.csv"))
    f = open(os.path.join(out, "progress.csv"), "a", newline="")
    w = csv.writer(f)
    if new:
        w.writerow(["minutes", "steps", "sps", "ep_rew_mean", "ep_len_mean_s", "penalty_scale", "terms_per_step"])

    class CB(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_ck = time.time() + 60 * a.ckpt_min
            self.next_print = 0.0
            self.deadline = t0 + 60 * a.max_minutes if a.max_minutes else None
            self.tacc, self.tn = {}, 0

        def _on_rollout_start(self):
            ps = min(1.0, 0.1 + 0.9 * self.num_timesteps / 4e6)
            self.training_env.env_method("__setattr__", "penalty_scale", ps)
            self.ps = ps

        def _on_rollout_end(self):
            buf = self.model.ep_info_buffer
            rew = float(np.mean([e["r"] for e in buf])) if buf else float("nan")
            ln = float(np.mean([e["l"] for e in buf])) * 0.02 if buf else float("nan")
            el = time.time() - t0
            terms = {k: round(v / max(1, self.tn), 4) for k, v in self.tacc.items()}
            self.tacc, self.tn = {}, 0
            w.writerow([round(el / 60, 2), self.num_timesteps, round((self.num_timesteps - done0) / max(el, 1e-6)),
                        round(rew, 3), round(ln, 2), round(getattr(self, "ps", 1.0), 3), json.dumps(terms)])
            f.flush()
            if time.time() >= self.next_print:
                sps = (self.num_timesteps - done0) / max(el, 1e-6)
                eta = (a.total_steps - self.num_timesteps) / max(sps, 1e-6) / 3600
                print(f"[{el / 60:6.1f} min] {self.num_timesteps:>10d} / {a.total_steps} steps ({sps:.0f}/s, "
                      f"{eta:.1f} h to go)  ep_rew {rew:8.2f}  ep_len {ln:5.1f} s", flush=True)
                self.next_print = time.time() + 60 * a.print_min
            if time.time() >= self.next_ck:
                save(f"{int(el // 60)}min_{self.num_timesteps}")
                print(f"checkpoint at {self.num_timesteps} steps", flush=True)
                self.next_ck += 60 * a.ckpt_min

        def _on_step(self):
            for inf in self.locals.get("infos", []):
                for k, v in inf.get("terms", {}).items():
                    self.tacc[k] = self.tacc.get(k, 0.0) + float(v)
                self.tn += 1
            if self.deadline and time.time() >= self.deadline and not stop["flag"]:
                print(f"session budget of {a.max_minutes:.0f} min reached: saving, resume in the next session", flush=True)
                stop["flag"] = True
            return not stop["flag"] and self.num_timesteps < a.total_steps

    remaining = a.total_steps - model.num_timesteps
    try:
        if remaining > 0:
            model.learn(total_timesteps=remaining, callback=CB(), reset_num_timesteps=False)
    finally:
        save(f"final_{model.num_timesteps}" if model.num_timesteps >= a.total_steps else f"stopped_{model.num_timesteps}")
        f.close()
        venv.close()
        print(f"saved: {model.num_timesteps} / {a.total_steps} steps", flush=True)
    return model.num_timesteps


def smoke(a):
    """Env (both crawls) + a 20 k-step train + a resume to 30 k steps."""
    import numpy as np
    from walk_env import WalkEnv
    for crawl in ("v1", "gentle"):
        e = WalkEnv(reward="v5", crawl=crawl)
        e.reset(seed=0)
        for _ in range(50):
            _, r, term, trunc, info = e.step(np.zeros(12))
        print(f"smoke env {crawl}: reward {r:.3f} terms {sorted(info['terms'])}", flush=True)
    out = os.path.join(a.out, "smoke")
    shutil.rmtree(out, ignore_errors=True)
    for total in (20000, 30000):
        b = argparse.Namespace(**{**vars(a), "out": out, "total_steps": total, "envs": 2, "ckpt_min": 60,
                                  "max_minutes": None, "print_min": 0.0})
        n = train(b)
        assert n >= total, (n, total)
    print("smoke: OK (train + resume)", flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="/kaggle/working/gurdy4_v5")
    ap.add_argument("--total-steps", type=int, default=30_000_000)
    ap.add_argument("--envs", type=int, default=max(2, (os.cpu_count() or 4)))
    ap.add_argument("--ckpt-min", type=float, default=15.0)
    ap.add_argument("--max-minutes", type=float, default=None, help="this session's training budget (then save + exit)")
    ap.add_argument("--print-min", type=float, default=3.0, help="minutes between progress lines")
    ap.add_argument("--reward", default="v5")
    ap.add_argument("--crawl", default="gentle", choices=["v1", "gentle"])
    ap.add_argument("--resume", default=None, help="a previous session's output dir (input dataset)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--baselines", action="store_true")
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    if a.smoke:
        return smoke(a)
    if a.baselines:
        baselines(a.out)
    train(a)


if __name__ == "__main__":
    main()
