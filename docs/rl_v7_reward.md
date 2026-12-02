# RL gait v7 reward: design (doc + tests only; NOT trained, NOT wired into the env)

Status 2026-12-02: `rl/reward_v7.py` (numpy pieces) + `tests/test_reward_v7.py` (7 host tests). No MuJoCo run, no
training, no box rented. The upload pack `dist/gurdy4_rl_v7.tar.gz` (sha256 38e49ce7...) still trains reward **v6** and
must be rebuilt after the wiring below.

## Why v6 cannot beat gentle25 (docs/results/2026-11-28g_rl_v6_dev1.md)

| finding in the v6 dev run | consequence | v7 change |
|---|---|---|
| every training term improved (track_lin 1.01 -> 1.45 ...) while the eval stayed flat (0.888 -> 0.885) | the reward is not the eval metric: Gaussian kernels on m/s, while the eval divides the error by the command | **score each gait cycle with exactly eval.py's normalised error** (`norm_cycle_error`) |
| the crawl alone already earns most of the tracking reward | the policy is paid for what the crawl does, not for improving it | **pay only for beating the scripted crawl on the same command** (`beat_base` = base error - error, clipped +-0.5; 0 for a zero residual) |
| forward / turning better, backward / sideways / standing worse | the residual traded directions; the mean hid it | **even sampling of the 7 eval directions** (`DirectionSampler`, each inside the crawl's capacity for that direction) + a **per-direction verdict guard** (`scenario_guard`: no direction > 10 % worse) |
| peak90 stayed near -1 per step (0/1 indicator, almost always 1) | no gradient on the 100 % torque peaks | **graded peak** (`peak_graded`: 0 at <= 80 % of the rating, 1 at 100 %) |
| stand error 0.075 vs 0.002 | the residual fidgets at zero command | **residual masked to zero at a zero command** (`mask_residual`) |
| torque hinge kept the mean torque at the crawl's level | it worked | **kept** (weight -2.0) |

Weights (`W7`): beat_base +4.0, torque_hinge -2.0, peak_graded -1.0, residual_cost -0.5 (mean squared residual), fall
-10. With these, a residual that buys 0.05 of normalised error but costs a large correction is not worth it (tested).

## What has to happen before a Vast run (NOT done)

1. **Base-error table** (box, minutes, no training): zero-residual rollouts of gentle25 on a command grid per direction
   (speed fractions 0.3-0.9 of capacity), storing the per-cycle normalised error -> `beat_base` looks up the base error
   of the current command by interpolation. The same rollouts give the per-direction **capacity** for the sampler.
2. **Env wiring** in `rl/walk_env.py` under `reward="v7"` (mirrors the v6 branches): DirectionSampler commands,
   mask_residual before applying the action, per-cycle `norm_cycle_error` vs the table, the W7 sum. The host has no
   MuJoCo, so the box's smoke test is its first run.
3. **Verdict**: `rl/v7_verdict.py` adds `scenario_guard` to its PASS rule (mean lower than gentle25 AND no direction
   more than 10 % worse AND no more falls).
4. **Dev run first, on the laptop under the GPU lock** (35 min, like rl_v6_dev1): go to Vast only if the dev eval
   improves with training AND the guard passes on at least one checkpoint. Otherwise no rental.
5. Rebuild the upload pack (`scripts/make_rl_v7_bundle.sh`, adding `rl/reward_v7.py`) and give the user the new sha256.

## Honest limits

* Nothing here is measured: the weights and the 10 % guard are design choices, not tuned values.
* The ceiling may be the gait itself: the torque study found a speed-independent hip-yaw floor (27.5 %), so a residual
  may not be able to beat a well-tuned crawl at all. v7 makes "do nothing" the zero point, so a run that cannot beat
  the crawl will show ~0 reward and fail the verdict instead of looking like progress.

## After rl_v7_dev1 (user decisions 2026-12-02, fixed BEFORE the second trial)

* **Re-scoped DEV eval** (78bc6dd): one scenario per direction at 0.8 x gentle25's measured capacity + standing
  (`rl/dev_eval.py`, `eval.py / v7_verdict.py --grid`). Reason: training a residual on 0.10-0.15 m/s stretches the gait
  and blows the torque budget (v5); the yardstick is what the crawl can physically do. gentle and gentle25 are re-scored
  on it first (`rl/rescore_crawls.py`). Earlier DEV numbers are on the old eval and not comparable.
* **Baseline measured inside the training env** (8640e01): `rl/v7_grid.py --in-env`, the env's own per-cycle error with
  the command-change resets of training, so a zero residual earns ~0.
* **Second trial**: `scripts/rl_v7_trial.sh` (35 min, under the lock), queued for 2026-12-03 07:00 IST after the LLM runs
  (`scripts/rl_v7_trial_queue.sh`), must end by 11:00 IST.
* **STOP RULE**: if the best checkpoint does not beat gentle25 on the re-scoped DEV eval with every direction within
  10 %, RL gait work stops and **"scripted gentle25 is the gait"** is recorded as the honest result.
