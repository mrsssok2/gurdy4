# Gait torque study: gentler crawl vs a stronger hip-yaw servo (2026-11-28, CPU only)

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

## Recommendation: A, the gentle crawl (flag `gentle_crawl`, off; `rl/crawl.py` preset "gentle")

* **Parameters:** cycle 1.2 s (was 0.8), lift 12 mm (was 20), stroke 50 mm, sway 30 mm (unchanged: same CoM margin).
* **Predicted:** 43 / 23 / 37 % (v1 measured 64 / 34 / 60).
* **Cost:** speed capacity 0.056 m/s instead of 0.083 (v1 reached 0.057 m/s forward in MuJoCo; expect about
  0.04 m/s).
* **Fallback if MuJoCo shows hip yaw above 50 %:** sway 25 mm (predicted 35 / 21 / 32 %, CoM margin 25 mm), then B.
* **Not changed:** robot.yaml (no servo change).
* **Tests** (`tests/test_crawl_gentle.py`, MuJoCo-free):
  * one foot up at a time, lift / stroke bounds, standing at zero command;
  * joint targets inside the URDF limits for both presets;
  * the calibration reproduces the measurement, and the gentle preset is predicted <= 50 % and below v1 on every
    joint.
