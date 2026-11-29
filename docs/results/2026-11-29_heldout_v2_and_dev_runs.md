# Gazebo runs, 2026-11-29 morning (queue under the GPU lock, after Gurdy 3.0's overnight run)

## Held-out claw v2: **3 / 3 PASS** (CLAUDE.md rule 1)

* **Scenario:** box at (2.1, -1.2), home (0.5, 1.1), committed in 917a067 BEFORE any run, never tuned on.
* **Thresholds:** the committed dev claw block, unchanged.
* **Flags (per run):** `leg_step_sequence claw_coupled claw_recentre`.
* **How run:** `scripts/heldout_claw_v2.sh`, 3 tries, one container at a time, nothing changed between tries.

| try | result | results dir |
|---|---|---|
| 1 | PASS | results/claw_mission_test/20261129_062336 |
| 2 | PASS | results/claw_mission_test/20261129_062514 |
| 3 | PASS | results/claw_mission_test/20261129_062652 |

| metric | mean | range | threshold |
|---|---|---|---|
| landing offset over the box | 7.6 mm | 6.5-9.3 mm | <= 20 mm |
| delivered error | 19.6 mm | 7.5-40.8 mm | <= 150 mm |
| touchdown | 0.203 m/s | 0.188-0.218 | <= 0.30 |
| tilt max (in the air) | 14.0 deg | 13.5-14.3 | <= 20 |
| grip force max | 5.0 N | 5.0 | <= 5.0 |
| mission time | 61.1 s | 60.3-61.9 | <= 150 |
| secured before takeoff / dropped / motors off in air / illegal transitions | 1 / 0 / 0 / 0 | all tries | 1 / 0 / 0 / 0 |

* No failures.
* Every try ran the re-centre after the crouch: the fix for held-out v1's 2/3 (`2026-11-28e_heldout_gazebo.md`).

## Dev runs (1 run each)

### Walk check: PASS (`results/walk_check_test/20261129_062130`)

The first walk in Gazebo on the robot's own legs: the scripted gentle25 crawl (flag `gentle_crawl`), with no teleport.

| check | value | threshold |
|---|---|---|
| goal error | 45.9 mm | <= 100 mm |
| mean speed | 0.068 m/s | >= 0.02 |
| mission time | 11.75 s | <= 90 s |

* **Real leg motion** (trace): hip yaw +-0.42 rad, knees -0.58 to +0.21 rad, 2-4 feet down, uneven progress with
  small slips back.
* **Speed:** 0.068 m/s is above MuJoCo's 0.043 m/s and the crawl's 0.056 m/s capacity. Not explained yet (possibly
  foot slip or body lunges).
* **Tilt check was vacuous** (INC-2026-11-29-01). It graded 0 deg because tilt was only recorded in the air; the real
  walking tilt is 5.4 deg max (0.9 mean). The grader is fixed; the 15 deg threshold is unchanged.

### Vision check run 1: FAIL, 0 camera frames (`results/claw_vision_test/20261129_062200`)

* `Locate` timed out after 12 s, followed by a safe emergency landing (0.193 m/s).
* The tracker received 0 frames: no Sensors system was loaded, so Gazebo never rendered the camera
  (INC-2026-11-29-02). Fixed in `gurdy4.gazebo.xacro`.

### Vision check run 2 (with the fix): FAIL at a later step (`results/claw_vision_test/20261129_062859`)

* **The camera now works in Gazebo:**
  * 281 frames, 141 detections, 132 reliable;
  * located in 0.4 s;
  * last estimate 4.8 mm from the true box;
  * landing over the box 12.2 mm (<= 20).
* **Re-centre and close:** the re-centre shifted the body 23 mm (x) and 9 mm (y), and the claw closed with 5 N.
* **New blocker:** "legs land: infeasible plan, leg 2 shift needs hip_yaw_1 = 0.648 rad, outside [-0.60, 0.60]".
  * After the re-centre the hip yaws sit at +0.34 / -0.40 rad (the body is offset over planted feet).
  * The following land sequence's body shift no longer fits the joint limits, even with the adaptive shift
    (INC-2026-11-28-05 class).
  * Not root-caused by a replay yet, not fixed.
