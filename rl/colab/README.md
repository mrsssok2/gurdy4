# Gurdy 4.0 RL v5 on Google Colab (free)

It's the same bundle and the same training script as the Kaggle version (`rl/kaggle/train_kaggle.py`). The difference is
where things live: checkpoints go to your Google Drive, so a disconnect loses at most the last 15 min.
No keys or secrets are involved: Drive access is the normal Colab popup.

## 1. Once: put the bundle on Drive

1. On the laptop: `scripts/make_kaggle_bundle.sh` builds `dist/gurdy4_rl_v5.zip` (9 files; the build refuses anything
   that looks like a secret or personal data).
2. In Google Drive (drive.google.com), make a folder **`gurdy4`** at the top of **My Drive**.
3. Upload `gurdy4_rl_v5.zip` into it. The path must be exactly `My Drive/gurdy4/gurdy4_rl_v5.zip`.
   (If you rebuild the bundle later, replace the file, keeping the same name.)

**Bundle updated on 2026-11-28 (evening):**
* the gentle25 preset;
* minibatch = rollout / 4 (512 on Colab's 2 CPUs; was 2560, which is not a factor of the 2048-step rollout);
* the projected total time;
* a numpy-free export of every checkpoint.

**Replace the zip on Drive** before the next session, keeping the same name. The running session keeps the old code
until it stops; the next session resumes from its checkpoints with the new settings.

## 2. Run

1. Open https://colab.research.google.com, then File -> Upload notebook -> `rl/colab/gurdy4_rl_v5_colab.ipynb`.
2. Runtime -> Change runtime type -> **CPU** is fine. PPO here is CPU-bound, so a GPU does not speed it up.
3. Runtime -> **Run all**. Allow the Google Drive popup.
   * **First time in a session:** cell 2 installs `numpy==2.5.5 mujoco==3.3.0 gymnasium==1.4.0 stable-baselines3==2.9.2`
     and then **restarts the runtime once by itself** ("session crashed" / reconnecting is expected). Press **Run all**
     again: cell 2 now sees the right versions, skips the install and prints them.
   * These are the versions that worked on Colab (Python 3.13). The older pins (sb3 2.4.1, gymnasium 1.0.0) pulled
     numpy 1.26, which fails with `numpy.dtype size changed`. If a future Colab image breaks the exact pins, the fallback
     is `pip install "numpy>=2" "mujoco>=3.3" "gymnasium>=1.1" "stable-baselines3>=2.5"`, then Runtime -> Restart session.
   * If cell 2's assert says numpy 1.x is loaded: Runtime -> Restart session, then Run all.
4. What it does:
   * a smoke test: about 3-5 min, and it must end with `smoke: OK (train + resume)`;
   * the baselines (first session only): about 10 min;
   * training.
5. Progress: one line every 3 min, with steps done, steps/s, hours to go and episode reward.
6. Checkpoints: every 15 min, in `My Drive/gurdy4/runs/v5/checkpoints/`.
7. **Keep the tab open.** Free Colab disconnects idle or closed tabs. One session stops by itself after about 3 h 50
   min in all: it saves and prints `session budget ... reached`.

## 3. Resume (after a disconnect or the 4 h stop)

Open the notebook again and press **Run all** (a new runtime installs + restarts once again, as above). Cell 1 prints `resume: True`, and training continues from
`runs/v5/checkpoints/latest.zip`. The step count continues, the baselines are skipped, and `progress.csv` keeps
appending. Repeat until cell 6 shows `num_timesteps` = 30000000.

The total length is a guess: 30 M steps on Colab's 2 CPUs is several sessions (an estimate; cell 5's "h to go" gives
the real number after a few minutes). You can evaluate a partial run at any time.

## 4. Bring the results back and evaluate on the laptop

**Why only the exports.** Colab uses numpy 2.5 / sb3 2.9. The laptop images (gurdy2/rl:cpu, gurdy2/ros:jazzy) have
numpy 1.26, and the SB3 `.zip` / VecNormalize `.pkl` files hold numpy-2 pickles that may not load there.

So every checkpoint is exported to `runs/v5/export/ckpt_*/`:
* `policy.json`: the weights as plain numbers, the observation normalisation, and SB3 reference actions;
* `policy.onnx`;
* `policy_state_dict.pt`.

The laptop loads only these, through `rl/policy_runtime.py`, which needs no SB3 / torch and works with any numpy or none.
Run notebook **cell 6** once for checkpoints saved before the export existed.


1. In Google Drive, right-click `gurdy4/runs/v5`, then Download. Drive zips the folder, e.g. `v5-2026...-001.zip`.
   If it splits it into several zips, unzip them all into one folder and pass that folder instead.
2. On the laptop:

       scripts/eval_kaggle_ckpt.sh ~/Downloads/v5-2026...-001.zip      # or the unzipped folder

   It copies only `export/` (the SB3 checkpoints are not copied), waits on the shared GPU lock and runs in the
   `gurdy2/rl:cpu` image. It first checks every export against its SB3 reference actions (1e-5), then writes to
   `rl/runs/kaggle_v5_<time>/`:
   * the best checkpoint by the per-gait-cycle tracking error, with GIFs;
   * the scripted v1 / gentle crawls measured the same way;
   * `comparison.md`.

## 5. Continue training on the laptop instead (optional)

    scripts/build_rl_np2_image.sh                                   # once: gurdy4/rl:np2 = gurdy2/rl:cpu + numpy-2 set
    scripts/rl_train.sh --resume ~/Downloads/v5-2026...-001.zip 120 # 120 min, 10 envs, same step counter

* This uses the same script with the same reward, crawl and total steps. Output: `rl/runs/colab_v5_resume/`.
* To go back to Colab, upload that folder's contents to `MyDrive/gurdy4/runs/v5/`.
* Not both at once: whichever has the newest `checkpoints/latest.zip` is the run.

## 6. Version-clash check in the ROS image (later, under the GPU lock)

    scripts/test_policy_ros_image.sh rl/runs/<run>/export/<ckpt>    # gurdy2/ros:jazzy, numpy 1.26: PASS if |a - a_sb3| <= 1e-5
