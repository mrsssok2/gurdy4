# Gurdy 4.0 RL v5 on a free Kaggle notebook

## What to upload (nothing else; no secrets, no keys)

1. **Dataset** `gurdy4-rl-v5`: upload `dist/gurdy4_rl_v5.zip`, built by `scripts/make_kaggle_bundle.sh`. It contains only:
   * `gurdy4_rl_v5/rl/walk_env.py`, `crawl.py`, `reward_v5.py`, `eval.py`, `policy_export.py`, `policy_runtime.py`;
   * `gurdy4_rl_v5/rl/model/gurdy4.xml` (the MuJoCo model of the current robot: 1476 g, X15-1809 knees);
   * `gurdy4_rl_v5/rl/kaggle/train_kaggle.py`;
   * this README.

   The script fails the build if any file contains anything that looks like a key, a token, an e-mail or a home path.
2. **Notebook**: import `rl/kaggle/gurdy4_rl_v5.ipynb` (File -> Import Notebook). Add the dataset as an input.
   Settings: Internet ON (for the pip install), accelerator optional (PPO here is CPU-bound). Packages: numpy 2.5.5,
   mujoco 3.3.0, gymnasium 1.4.0, sb3 2.9.2 (the set that works on Colab; if numpy changes, restart the session once).
3. **Run**: Save Version -> **Save & Run All (Commit)**. It does:
   * a smoke test (both crawls, a short train + resume, about 3 min);
   * baselines: the scripted crawls v1 + gentle measured in MuJoCo -> `baselines.json`;
   * training to 30 M steps, with checkpoints every 15 min in `/kaggle/working/gurdy4_v5/checkpoints`.
4. **If the session ends early** (time limit): make a new version of the notebook and add the previous version's output
   as a second input. The notebook finds `checkpoints/latest.zip` and continues from the same step count.

## Bring it back and evaluate locally

Download the version's output (`gurdy4_v5_output.zip`), then:

    scripts/eval_kaggle_ckpt.sh ~/Downloads/gurdy4_v5_output.zip

It runs under the shared GPU lock, in the gurdy2/rl:cpu image (read-only use). It:
* picks the best checkpoint (mean tracking error per gait cycle over all scenarios + falls);
* runs the full eval + GIF;
* evaluates the scripted v1 and gentle crawls the same way;
* prints the comparison: scripted crawl vs residual policy.
