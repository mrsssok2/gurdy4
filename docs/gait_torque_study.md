# Gait torque study: gentler crawl vs a stronger hip-yaw servo (2026-11-28, CPU only; gentle measured on Colab)

**Problem:** walking (the scripted crawl, MuJoCo, 2026-11-27) ran the joints at 64 / 34 / 60 % of their ratings on
average (hip yaw / pitch / knee), with peaks at 100 %. Target: <= 50 % typical.

**What the measurement already says:**
* **The same torque under every command:** 64-66 / 34-35 / 60-62 % for forward 0.10, forward 0.15, backward,
  sideways and turning. The stride is capped at 5 cm in all of them, so the torque comes from the gait's own joint
  motion, not from the commanded speed.
* **Standing costs almost nothing:** 0 / 11 / 0 %. So it is the servos driving the joints along the gait path, not
  holding the weight.

**Model (ESTIMATE, one calibration point):** torque %_j = standing %_j + c_j x RMS joint speed_j of the crawl's target
trajectory (URDF IK, MuJoCo-free).
* c_j is calibrated so the v1 crawl reproduces the measurement exactly.
* v1's peaks were saturated (100 %), so its means are already clipped: the predicted reductions are approximate.
* The Kaggle notebook measures both presets in MuJoCo before training (`baselines.json`); those numbers replace these
  predictions.

`scripts/gait_torque_study.py` output:

## Calibration (v1 crawl, MuJoCo measurement)

measured walking % (yaw, pitch, knee): 64, 34, 60; standing: 0, 11, 0
c_j (% per rad/s RMS): hip_yaw 20.6, hip_pitch 12.9, knee 17.7

## Best crawl parameter sets (speed capacity >= 0.04 m/s, CoM margin = sway >= 25 mm)

| cycle s | lift mm | stroke mm | sway mm | speed capacity m/s | predicted % yaw / pitch / knee (est.) |
|---|---|---|---|---|---|
| 1.6 | 12 | 50 | 25 | 0.042 | 26 / 19 / 24 |
| 1.6 | 15 | 50 | 25 | 0.042 | 26 / 20 / 25 |
| 1.6 | 20 | 50 | 25 | 0.042 | 26 / 22 / 26 |
| 1.4 | 12 | 50 | 25 | 0.048 | 30 / 20 / 27 |
| 1.4 | 15 | 50 | 25 | 0.048 | 30 / 21 / 28 |
| 1.4 | 20 | 50 | 25 | 0.048 | 30 / 23 / 30 |
| 1.6 | 12 | 50 | 30 | 0.042 | 32 / 20 / 28 |
| 1.6 | 15 | 50 | 30 | 0.042 | 32 / 21 / 29 |

## Options (forward command; predictions are estimates, see the docstring)

| option | crawl | predicted % yaw / pitch / knee | speed capacity m/s | mass g | T/W (100 g) | hover min (100 g) | extra cost USD | offline mass check (<= 1.5 kg) |
|---|---|---|---|---|---|---|---|---|
| now | v1 | 64 / 34 / 60 | 0.083 | 1476 | 4.84 | 6.0 | +0 | pass |
| A: gentle crawl | gentle | 43 / 23 / 37 | 0.056 | 1476 | 4.84 | 6.0 | +0 | pass |
| B: X15-1809 hip yaw | v1 | 18 / 34 / 60 | 0.083 | 1576 | 4.55 | 5.4 | +200 | FAIL |
| C: both | gentle | 12 / 23 / 37 | 0.056 | 1576 | 4.55 | 5.4 | +200 | FAIL |

## Findings

* **Body sway costs more torque than lift.** Every best parameter set uses the smallest sway. Sway also sets the CoM
  margin with one foot up (= the sway), so it cannot go below about 25 mm.
* **A longer cycle helps most:** the swinging leg moves the same distance more slowly. Its price is speed: capacity =
  stroke / (0.75 x cycle).
* **The X15-1809 on hip yaw (B) fixes only hip yaw.** It does nothing for the knee (already an X15-1809, still 60 %).
  It costs +100 g (over the 1.5 kg mass target), T/W 4.84 -> 4.55, hover 6.0 -> 5.4 min, and about +$200.

## Measured: the gentle crawl in MuJoCo (2026-11-28, Colab baselines of the RL v5 notebook)

| crawl | predicted % (yaw / pitch / knee, one-point model) | **measured %** | forward 0.10 command | falls |
|---|---|---|---|---|
| v1 | (calibration) | 64 / 34 / 60 | 0.057 m/s | 0 |
| gentle (1.2 s, 12 mm lift, 30 mm sway) | 43 / 23 / 37 | **52 / 22 / 46** | **0.042 m/s** | 0 |

* **Prediction vs measurement:** hip pitch matched (22 vs 23). Hip yaw and the knee came out 9 points higher than
  predicted. **Hip yaw misses the 50 % target (52 %).**
* **Speed:** 0.042 m/s, as expected (about 0.04).
* **Why the model missed:** the one-point model assumed all walking torque scales with joint speed. The two-point
  refit (a line per joint through both measurements) shows a large part that does not:
  * fixed floor: hip yaw 27.5 %, knee 23.1 %, hip pitch 10.2 % (standing: 0 / 11 / 0 %);
  * slope: 11.8 / 10.9 / 13.5 % per rad/s RMS.

  Something costs torque in every step regardless of the gait speed: probably stance loads, e.g. the feet scrubbing
  sideways during the body sway. That is not proven. It means slowing the gait has diminishing returns.

## Fallback: "gentle25" (flag `gentle_crawl`, `rl/crawl.py` preset "gentle25")

Same as gentle, with the body sway 25 mm instead of 30 (the CoM margin with one foot up is 25 mm, still over the 20 mm
leg_load check). **Not measured yet:** the notebook's baselines measure it on the next session.

| crawl | one-point model | two-point refit (ESTIMATE) | speed capacity |
|---|---|---|---|
| gentle25 | 35 / 21 / 32 % | **48 / 21 / 43 %** | 0.056 m/s |
| (candidate, not a preset) 1.4 s, 25 mm sway | 30 / 20 / 27 % | 45 / 19 / 40 % | 0.048 m/s |
| (candidate, not a preset) 1.6 s, 25 mm sway | 26 / 19 / 24 % | 43 / 18 / 38 % | 0.042 m/s |

* **The refit, which matches both measurements, predicts 48 % hip yaw for gentle25:** under 50 % but with little
  margin, not the ~35 % of the one-point model.
* If gentle25 measures over 50 %, the next gait step (1.4 s, 25 mm) buys only about 3 more points at 15 % less speed.
* Past that, the floor makes **option B (X15-1809 on hip yaw)** the remaining lever. Its cost: +100 g, over the 1.5 kg
  target; T/W 4.55; hover 5.4 min; +$200.
* Hip pitch and the knee are under 50 % in every measured or refitted case.

## Measured: gentle25 in MuJoCo (2026-11-28 11:22 UTC, laptop, `scripts/eval_crawl_preset.sh`)

All three presets were measured in one run: gurdy2/rl:cpu, CPU MuJoCo, under the GPU lock, about 20 s. gentle and v1
reproduce the earlier numbers exactly (Colab 52 / 22 / 46 %, laptop 2026-11-27 64 / 34 / 60 %), so the runs are
comparable.

| crawl | sway | forward 0.10: torque % mean (yaw / pitch / knee) | mean over the 5 walking scenarios | turn 0.4 rad/s | forward 0.10 achieved | falls | steps with a joint > 90 % (forward) |
|---|---|---|---|---|---|---|---|
| v1 | 30 mm, 0.8 s | 64 / 34 / 60 | 65 / 34 / 61 | 66 / 34 / 62 | 0.057 m/s | 0 | 90 % |
| gentle | 30 mm, 1.2 s | 52 / 22 / 46 | 54 / 22 / 47 | 58 / 22 / 50 | 0.042 m/s | 0 | 63 % |
| **gentle25** | 25 mm, 1.2 s | **46 / 19 / 41** | **48 / 18 / 42** | 54 / 18 / 45 | **0.043 m/s** | **0** | 59 % |

**Results:**
* **Straight walking meets the <= 50 % target** on every joint (forward, backward, sideways: hip yaw 46-47 %).
* **The prediction held:** the two-point refit predicted 48 / 21 / 43 %; measured 46 / 19 / 41 % forward.
* **Turning misses:** hip yaw at 54 % in the turn, and the turn reaches only 0.27 of 0.4 rad/s.
* **Peaks are unchanged:** every walking scenario still reaches 100 % on every joint, and 59 % of forward steps have
  a joint over 90 %. The improvement is in the mean, not the peaks.
* **Standing peaks:** the max torque while standing (97 / 38 / 62 %) is identical in all presets: probably the
  settle after the reset drop, not walking.
* **Cost:** no speed lost against gentle (0.043 vs 0.042 m/s), 0 falls, and tracking error per cycle is better than
  gentle (0.797 vs 0.940); v1 is 0.582.

## Recommendation (updated)

1. **gentle25 is the gait to use** (measured 46 / 19 / 41 % straight, 0 falls). It meets the <= 50 % typical target
   except turning, where hip yaw is at 54 %.
2. **Open:** the turn (54 %), and the peaks, which still saturate. The options are the 1.4 s cycle for turns (refit
   ~3 points less) or a residual policy that lowers the peaks. A user decision, not taken here.
3. The RL v5 run currently trains over **gentle**. Switching it to gentle25 would be a new run, not a resume, because
   the residual policy is tied to its base gait.
4. The flag stays off. robot.yaml is not changed.

Tests (`tests/test_crawl_gentle.py`, MuJoCo-free):
* all three presets: one foot up at a time, lift / stroke bounds, standing at zero command, joint targets inside the
  URDF limits;
* the two-point refit reproduces both measurements.
