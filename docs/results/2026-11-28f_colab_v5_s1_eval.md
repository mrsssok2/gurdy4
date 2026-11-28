# Colab RL v5, session 1: local eval (2026-11-28, laptop, MuJoCo CPU, under the GPU lock)

**Run:** reward v5, residual over the **gentle** crawl, 2 envs, 4.02 M steps, 217 min on Colab; minibatch 2560 (the
old bundle). Download `v5-20261128T115515Z-1-001.zip`: one zip, not split. 14 numbered checkpoints + `stopped_4016360`.

## Export (version-clash guard)

* **The np2 image was not built.** Three attempts:
  * the default torch would have pulled the CUDA wheels (stopped);
  * the CPU torch download timed out after 12 min (pytorch.org);
  * the retry failed with a hash mismatch (truncated download).
* **Used instead: `scripts/rl_export_portable.sh`** (`rl/portable_ckpt.py`) in gurdy2/rl:cpu (numpy 1.26, sb3 2.4.1).
  * weights from the zip's `policy.pth` (torch, `weights_only=True`);
  * observation statistics from the VecNormalize pickle with a restricted unpickler: numpy arrays only, everything
    else stubbed, nothing executed;
  * the SB3 policy rebuilt with the zip's `policy_kwargs`, strict `load_state_dict`.
* **Caveat:** the reference actions come from sb3 2.4.1's forward pass on the identical weights, not from sb3 2.9.2.
* **All 15 checkpoints exported:** max |a - a_sb3| <= 6.4e-7 on onnx / numpy / pure Python (tol 1e-5).
* **ROS check:** `scripts/test_policy_ros_image.sh` on the best export, inside **gurdy2/ros:jazzy** (Python 3.12.3,
  numpy 1.26.4): onnx 2.4e-7, numpy 3.1e-7, python 3.1e-7: **PASS**.

## Checkpoint pick

Mean normalised tracking error per gait cycle over the 6 scenarios (15 s each; lower is better):

| checkpoint | 15 min | 30 | 45 | 60 | 75 | 90 | 105 | 120 | 135 | 150 | 165 | 180 | 195 | 210 | stopped (4.0 M) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| error | **1.011** | 1.383 | 1.553 | 1.152 | 1.207 | 1.196 | 1.309 | 1.282 | 1.322 | 1.316 | 1.470 | 1.468 | 1.505 | 1.375 | 1.337 |

The best checkpoint is the first one (0.28 M steps, near the zero-residual start). Training made the eval worse, while
every reward term improved (track_lin 0.51 -> 0.60, track_yaw 0.47 -> 0.53, torque -0.092 -> -0.071 per step, episode
reward 376 -> 495).

## Best checkpoint vs the scripted crawls (full eval, deterministic, no observation noise)

| run | tracking error per cycle | falls | forward 0.10: vx | torque % mean (yaw / pitch / knee) | torque % peak | walking steps with any joint > 90 % |
|---|---|---|---|---|---|---|
| scripted gentle | 0.940 | 0 | 0.042 | 54 / 22 / 47 | 100 / 100 / 100 | 65 % |
| scripted gentle25 | **0.797** | 0 | 0.043 | **48 / 18 / 42** | 100 / 100 / 100 | **60 %** |
| v5 best (ckpt_15min_282624) | 1.004 | 0 | 0.047 | 56 / 26 / 48 | 100 / 100 / 100 | 68 % |
| v5 last (ckpt_stopped_4016360) | 1.337 | 0 | 0.066 | 63 / 37 / 57 | 100 / 100 / 100 | 82 % |

* Torque columns are means over the 5 walking scenarios.
* Per-scenario error, gentle / best / last:

  | scenario | gentle | best | last |
  |---|---|---|---|
  | forward 0.10 | 0.995 | 1.026 | 1.274 |
  | backward | 0.859 | 0.933 | 1.580 |
  | sideways | 1.109 | 1.213 | 1.706 |
  | turn | 1.756 | 1.749 | 2.275 |
  | stand | 0.002 | 0.122 | 0.214 |

* GIFs (current view | low side view):
  * `rl/runs/colab_v5_s1/walk_forward.gif`: the best policy;
  * `rl/runs/colab_v5_s1/compare_scripted_vs_policy.gif`: scripted gentle (top) vs the best policy (bottom).

## Why the policy got worse

* **The command range exceeds the base gait.** Training samples vx up to 0.15 m/s and vy up to 0.10, and half the
  samples are >= 50 % of the limit. The gentle crawl's speed capacity is 0.056 m/s.
* **So track_lin pays the residual to stretch the gait.** The last policy walks faster (0.066 vs 0.042 m/s forward),
  but:
  * torque is back to v1 levels (63 / 37 / 57 %, 82 % of steps over 90 %);
  * it yaws on straight commands (±0.03-0.07 rad/s) and drifts sideways (vy 0.018).
* **The torque penalties are too small to stop it:** about 0.07-0.09 per step, against about 1.2 per step of tracking
  reward.
* **The yaw kernel is lenient:** SIG_YAW 0.02 means 0.07 rad/s of drift still earns 0.78 of the yaw term. The eval
  normalises yaw by 0.2 rad/s.
* **Standing:** the residual also fidgets at zero command. The stand error is 0.12-0.21 vs 0.002 scripted; the
  `stand_still` penalty grew in training, -0.008 -> -0.023 per step.

## Recommendation: fix the reward first, then restart on gentle25 (do not continue session 1)

1. **Command range = what the base gait can do:** |vx|, |vy| <= the crawl's speed capacity (0.056 m/s for gentle25),
   |wz| <= ~0.3 rad/s (measured 0.27-0.31). Or reward only the part of the command the crawl can serve.
2. **Torque:** a hinge above 50 % of rating with a weight comparable to tracking, plus a peak term (share of steps
   over 90 %). These are the measured targets.
3. **Yaw / lateral drift:** a tighter yaw kernel (about 0.005) or an explicit drift penalty on non-turn commands.
4. **Standing:** a residual-magnitude penalty at zero command.
5. **Base gait: gentle25.** It is the best measured option (0.797 error, 48 % hip yaw). A residual is tied to its base
   gait, so the change needs a new run anyway.
6. **Before any Colab hours:** a short laptop dev run (30-60 min, rule 1) to check the eval improves with training.

Continuing session 1 would only add steps to a policy whose eval worsens with every checkpoint.
