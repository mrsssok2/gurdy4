# Gurdy 4.0 RL walking gait: first night (2026-11-27, MuJoCo + PPO, CPU)

**Verdict (honest): not a usable learned gait yet.**
* **The scripted crawl walks:** 0 falls, every command tracked within ~0.05 m/s except 0.15 m/s, which it cannot
  reach.
* **The best residual RL policy (v4, 30 min) does not beat it.** Mean normalised tracking error 0.646 against the
  crawl's 0.607 (lower is better), and the torque is the same.
* **Pure RL (v3) never left standing** in the time it had.
* **What RL added tonight:** nothing measurable. It trades better backward walking for worse forward walking.

Nothing here is wired into the robot. The flag `rl_gait` is off; walking in Gazebo is still the teleport stand-in.

## Setup

* **Model:** `rl/gen_mjcf.py` converts the current URDF (from the xacro + robot.yaml) to `rl/model/gurdy4.xml`:
  * 1476 g;
  * 12 position servos with the robot.yaml force limits: hip yaw KST X12-508 0.61 N.m, hip pitch / knee KST
    X15-1809 2.16 N.m. Stiffness 15 / 40 / 40 N.m/rad is an estimate;
  * rotors and claw fingers locked;
  * it settles at 0.151 m on 4 feet (URDF FK: 0.152).
  * Test: `tests/test_rl_model.py`.
* **Environment:** `rl/walk_env.py`, Gurdy 3.0 structure, reused read-only.
  * Policy at 50 Hz, physics 500 Hz.
  * Observation (50): gravity, gyro, body velocity (optical flow), joints, previous action, command, gait clock.
  * Episode 12 s. A fall = tilt > 50 deg, base < 8 cm, or any non-foot contact.
* **Training:** SB3 PPO in the existing `gurdy2/rl:cpu` image, used read-only (`docker run --rm`).
  * 10-11 envs, ~1.9-2.4 k samples/s.
  * Checkpoints every 15 min.
  * Stopped by itself at 23:15 IST.

## What was run (one change at a time, each for a reason)

| run | reward / action | steps | why it changed | result |
|---|---|---|---|---|
| walk_v1 | tracking exp(-err^2/(kappa c)^2) as a product of linear and yaw; torque-margin penalty | 4.1 M (30 min) | smoke test: the first weights clipped every step to 0; torque penalty -2.0 -> -0.1 | the reward rose from staying up, not from tracking: velocity error 0.116 -> 0.105 m/s, torque 75-78 % of rating, yaw drift -0.38 rad/s |
| walk_v2 | separate linear / yaw tracking, torque <= ~50 % terms, smaller action scale, 1 s standing warm-up | 2.0 M (15 min) | v1 breakdown | stands still: torque 9-22 %, no yaw drift, no motion |
| walk_v3 | legged_gym kernels exp(-err^2/sigma) (standing under a move command ~ 0), commanded-but-still penalty, air time 0.2-0.4 s, min-magnitude commands | 2.1 M (15 min) | v2 stood still | still stands: an exploration problem |
| **walk_v4** | **residual: scripted crawl (`rl/crawl.py`) + 0.15 rad x policy**, v3 reward and safety terms | **9.5 M (81 min)** | v3 never found a gait | walks (the crawl does); RL does not improve it |

## Fair comparison (per-cycle tracking error: velocity averaged over each 0.8 s gait cycle vs the command)

All runs are MuJoCo, deterministic, without observation noise, the same scenarios and seeds. Each cell gives:
error per cycle |v_xy| m/s, |wz| rad/s / torque % of rating, mean (yaw, pitch, knee). There were **0 falls in every
cell**. The max torque reached 100 % in every walking scenario, for all three variants.

| scenario | scripted crawl alone | v4 residual RL (best, 30 min) | v3 pure RL (15 min) |
|---|---|---|---|
| forward 0.10 m/s | **0.046**, 0.043 / 64, 34, 60 | 0.063, 0.043 / 67, 41, 58 | 0.100, 0.002 / 7, 15, 12 (stands) |
| forward 0.15 m/s | **0.095**, 0.043 / 64, 34, 60 | 0.127, 0.041 / 67, 41, 58 | 0.150, 0.003 / 7, 15, 12 (stands) |
| backward 0.10 m/s | 0.036, **0.074** / 65, 35, 61 | **0.027**, 0.079 / 68, 42, 62 | 0.099, 0.001 / 5, 16, 16 (stands) |
| sideways 0.08 m/s | **0.024**, 0.077 / 65, 35, 61 | 0.026, **0.046** / 68, 42, 62 | 0.080, 0.006 / 11, 19, 11 (stands) |
| turn 0.4 rad/s | **0.014, 0.111** / 66, 34, 62 | 0.016, 0.114 / 71, 40, 62 | 0.002, 0.400 / 11, 18, 11 (stands) |
| stand (zero command) | 0.000, 0.000 / 0, 11, 0 | 0.001, 0.002 / 10, 17, 11 | 0.001, 0.001 / 5, 15, 13 |
| **mean normalised error (all 6)** | **0.607** | 0.646 | 0.851 |

* **Torque.** The crawl and the residual policy both run at ~60-70 % of the hip-yaw and knee ratings on average.
  86-92 % of walking steps have some joint above 90 % of its rating. That is **over the ~50 % target**, and neither
  the scripted gait nor RL meets it yet. The 0.61 N.m hip-yaw servo is the tightest joint.
* **v4 checkpoints** (mean normalised error): 15 min 0.728, **30 min 0.646**, 45 min 0.879, 60 min 0.884, 75 min
  0.700, final (81 min) 0.738. No monotonic improvement.
* **Why RL added little (likely, not proven).** The v4 reward tracks the velocity filtered over 0.2 s with a strict
  kernel. The crawl's stride surges by about +-0.3 m/s inside every 0.8 s cycle, so even a perfect average speed
  scores almost no linear tracking. The reward therefore mainly asks the policy to smooth the surges, which it did not
  learn in 9.5 M steps.

## Files

* GIFs (current view | low side view, legs visible under the rotors):
  * `rl/runs/scripted_crawl/walk_forward.gif`;
  * `rl/runs/walk_v4/walk_forward.gif` (best checkpoint);
  * `rl/runs/walk_v4/walk_30min.gif` (side view, 10 s);
  * `rl/runs/walk_v4/compare_scripted_vs_v4_30min.gif` (scripted on top, RL below);
  * `rl/runs/walk_v3/walk_forward.gif`.
* Evals: `rl/runs/*/eval.md|json`; v1 breakdown `rl/runs/walk_v1/breakdown.md`; per-term training logs in
  `rl/runs/*/progress.csv`.
* Best v4 checkpoint (committed): `rl/runs/walk_v4/checkpoints/ckpt_30min_3604480.zip` + `vecnorm_30min_3604480.pkl`.
* Reproduce: `docker run --rm -v $PWD:/w -w /w gurdy2/rl:cpu python3 rl/eval.py --run walk_v4 --pick --gif`.

## Next (suggestions, not done)

1. **Tracking reward that fits a crawl:** track the velocity averaged over a gait cycle (or use a wider sigma). The
   reward should match the metric.
2. **Torque:** a lower body / shorter stroke in the scripted crawl, or penalise the hip-yaw ratio specifically. The
   X12-508 hip yaw is the limiting servo, as the knee trade study warned.
3. **Longer residual training** (Gurdy 3.0 needed 60 M steps; tonight was 9.5 M) and domain randomisation before any
   Gazebo transfer.
