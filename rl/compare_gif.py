"""Side-by-side GIF: scripted crawl alone (top) vs a residual policy (bottom), each as current view | low side view,
same command, same seed.   python3 rl/compare_gif.py --ckpt <v4 zip> --out rl/runs/compare_crawl_vs_v4.gif
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def label(img, text):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    ImageDraw.Draw(im).rectangle([0, 0, 8 * len(text) + 10, 18], fill=(255, 255, 255))
    ImageDraw.Draw(im).text((5, 3), text, fill=(0, 0, 0))
    return np.asarray(im)


def frames(model, norm, cmd, seconds, size, reward="v4", crawl="v1"):
    from walk_env import WalkEnv
    env = WalkEnv(obs_noise=False, render=True, reward=reward, render_size=size, crawl=crawl)
    obs, _ = env.reset(seed=0, options={"command": cmd})
    out = []
    for k in range(int(seconds / env.dt)):
        if model is None:
            a = np.zeros(12)
        else:
            a = model.predict(norm.normalize_obs(obs[None]) if norm is not None else obs[None], deterministic=True)[0][0]
        obs, _, term, trunc, _ = env.step(a)
        if k % 3 == 0:
            out.append(env.render_views())
        if term or trunc:
            obs, _ = env.reset(seed=1, options={"command": cmd})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cmd", type=float, nargs=3, default=[0.10, 0.0, 0.0])
    ap.add_argument("--seconds", type=float, default=8.0)
    a = ap.parse_args()
    import imageio
    import eval as E
    model, norm = E.load(a.ckpt)
    size = (240, 320)
    top = frames(None, None, a.cmd, a.seconds, size, "v4", E.CRAWL)              # the crawl the policy rides on
    bot = frames(model, norm, a.cmd, a.seconds, size, E.REWARD, E.CRAWL)
    name = os.path.basename(a.ckpt)
    grid = [np.vstack([label(t, f"scripted crawl, cmd {tuple(a.cmd)}"), label(b, f"residual RL {name}")])
            for t, b in zip(top, bot)]
    imageio.mimsave(a.out, grid, duration=0.06, loop=0)
    print(f"{a.out}: {len(grid)} frames {grid[0].shape}")


if __name__ == "__main__":
    main()
