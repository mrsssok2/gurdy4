# Claw run 2026-11-28 03:36 (5th Gazebo attempt): analysis (CPU only)

Run: `results/claw_mission_test/20261128_033634` (trace excerpt: `tests/data/claw_run_20261128_033634_carry.csv`).
* **Progress:** the grasp holds through the lift; the previous false "lost" is gone.
* **New failure:** "legs land: object lost from the claw" at 28.65 s, during the 3rd leg re-placement, with the box
  held.

## Timeline (from the trace)

| time (s) | phase | finger left / right (mm) | opening (mm) | force estimate (N) | box z (m) | box - robot, y (mm) |
|---|---|---|---|---|---|---|
| 23.05 | secured; body starts rising | 25.2 / 26.1 | 51.2 | 5.0 | 0.020 | +0.5 |
| 24.25 | body at land height (raise 4/4 done) | 28.3 / 21.7 | 50.0 | 5.0 | 0.064 | +5.1 |
| 24.5-27.0 | legs 0 and 2 re-placed (body shifts along x) | ~28 / ~22 | 50.0 | 5.0 | 0.063 | +5 to +6 |
| 27.35 | leg 1 shift (body moves along y = the finger axis) | 33.8 / 16.2 | 50.0 | 5.0 | 0.063 | +15.0 |
| 27.40-27.45 | body stops | 30.7 / 19.3 -> 27.6 / 22.5 | 50.0 | **0.0** (2 samples) | 0.063 | +11.6 -> +5.9 |
| 28.50 | leg 1 unshift (fast; roll 0.024 rad) | 28.8 / 21.2 | 50.0 | 5.0 | 0.061 | +4.8 |
| 28.55-28.65 | body stops | 26.8 / 23.2 -> 32.1 / 17.9 | 50.0 | **0.0** (3 samples) | 0.060-0.061 | -0.3 -> +8.8 |
| 28.65 | | | 50.0 | | 0.061 | -> "lost" |

## Verdict: another false detection, not a slip

* **The box was still clamped.** The opening was exactly 50.0 mm (the box width) from 23.35 s to the end. The box
  was 6 cm above the floor, moving with the robot (x offset constant at 19-20 mm).
* **What moved:** both fingers slid TOGETHER by up to +-6 mm whenever the body shifted along the finger axis.
  Each finger pushes with its 5 N cap towards the other, so the net force on the clamped box is zero and nothing
  centres the pair. The box and both fingers move as one unit; only joint damping resists.
* **Why it read as lost:** the estimator took the FASTEST SINGLE FINGER as "travel" (up to 64 mm/s here) and reported
  0 N. On the second swing that lasted 3 samples = 0.15 s, the persistence limit added after run 4.
* **Real effects to watch:**
  * the box sagged about 3 mm (z 0.0633 -> 0.060) during the fast unshift;
  * it hangs 19 mm forward of the claw centre (landing offset 12 mm; the fingers are 20 mm wide), so it is gripped
    near its edge.

## Fix (smallest; replay tests first; thresholds unchanged)

* `GzClawPlant.sample()`: travel = |rate of change of the opening| (ql + qr), not the per-finger maximum. Closing
  on nothing or a slipping object changes the opening; a common-mode swing does not.
* Tests replay this run's measured finger joints:
  * the claw stays "holding" with >= 2 N estimated through every swing;
  * a real drop injected at 27.0 s is still "lost" within 0.15 s.
* The run-4 replay tests still pass.

## Decision (user, 2026-11-28): couple the fingers (flag `claw_coupled`, on in claw_mission_test.sh)

The claw is one KST X12-508 servo + rack-and-pinion (design.md 4, parts.md), so symmetric fingers are the faithful
model. Implemented like Gurdy 3.0:
* **Controller:** `gurdy4_control/CoupledGripperController`, copied from gurdy3 (which is not modified). It runs in
  gz_ros2_control at 500 Hz: one squeeze effort u per finger, plus a spring-damper on the finger difference.
* **Gains:** robot.yaml `claw.coupling` kp 150 N/m, kd 0.5 N.s/m. The stability bounds for the 8 g finger are 250 and
  1.0. Per-finger effort is clamped at the 5 N servo rating.
* **Host simulation of the law:**
  * the 03:36 offset pair (33.8 / 16.2 mm) settles centred;
  * the 80 g box at 2 m/s^2 moves the pair about 0.5 mm (uncoupled: to the travel limits);
  * the squeeze is unchanged.
* **Replays:** both recorded traces (14:25, 03:36) replayed through the coupled plant stay "holding"; an injected
  drop is "lost" within 0.15 s.
* **NOT RUN in Gazebo.** New for that run: a C++ package to build, and gz_ros2_control running next to the gz joint
  position controllers of the legs.

## Open risk for the flight (before the coupling decision above)

Two force-capped fingers do not centre the object. In flight accelerations the box can drift sideways until a finger
reaches its travel limit (0 or 45 mm), i.e. up to +-20 mm for a 50 mm box. If the next run shows that, the usual fix
is to hold one finger in position as an anvil and squeeze with the other. Still unseen in Gazebo: the last leg
re-placement, the takeoff with 80 g, the flight, the landing, the release.
