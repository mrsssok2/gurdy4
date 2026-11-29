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
  * last estimate 4.8 mm from the true box (correction: that is the last detection, on the ground after the crouch;
    the Locate estimate the landing used was ~10 mm short, see run 4);
  * landing over the box 12.2 mm (<= 20).
* **Re-centre and close:** the re-centre shifted the body 23 mm (x) and 9 mm (y), and the claw closed with 5 N.
* **New blocker:** "legs land: infeasible plan, leg 2 shift needs hip_yaw_1 = 0.648 rad, outside [-0.60, 0.60]".
  * After the re-centre the hip yaws sit at +0.34 / -0.40 rad (the body is offset over planted feet).
  * The following land sequence's body shift no longer fits the joint limits, even with the adaptive shift
    (INC-2026-11-28-05 class).
  * Root-caused and fixed afterwards (INC-2026-11-29-03, below).

### Vision check run 3: FAIL, same step (`results/claw_vision_test/20261129_065856`, build with 0d01e19)

* 0d01e19 added a leg-order search on the old shift rule. This run landed 32.4 mm from the box (> 20 mm, a FAIL on its
  own), re-centred 34.5 mm + 4.3 deg, and "legs land" faulted again: hip_yaw_1 = 0.672 rad. Replayed at the planning
  instant (t = 25.65 s): no order is feasible on the old rule.
* **Root cause (INC-2026-11-29-03):** the support shift was measured from the current body, not from the planted
  feet. After a large re-centre the body sits off-centre (here 50 mm in front of the side-feet line), so the shift
  stacked on the offset. 0d01e19's plan for run 2 would have kept only 4.3 mm of real CoM margin (design 25 mm).
* **Fix 18fcb49:** the shift is the CoM margin inside the edge between the lifted leg's planted neighbours (40..25 mm),
  and every IK target must be reached within 2 mm. Replays: run 3 plans (2, 1, 3, 0); run 2 and 05:47 plan in the
  configured order; 144 synthetic re-centres keep >= 25 mm margin (old rule: 71 below 24 mm). Limits unchanged.

### Vision check run 4 (18fcb49): **PASS** (`results/claw_vision_test/20261129_090537`), dev, 1 run

| check | value | threshold |
|---|---|---|
| completed | 1 | 1 |
| landing over the box | 19.2 mm | <= 20 mm |
| secured before takeoff | 1 | 1 |
| delivered | 59.7 mm | <= 150 mm |
| touchdown | 0.193 m/s | <= 0.3 |
| tilt | 14.5 deg | <= 20 |
| mission time | 58.1 s | <= 150 s |

* The first complete camera-guided claw mission in Gazebo: 613 frames, 407 reliable detections; re-centre 21.6 mm +
  3.3 deg; legs land 24.25 -> 32.0 s in the configured order.
* **Caveat:** this run's stance replays feasible under BOTH shift rules (its re-centre was smaller), so the hard case
  (runs 2 and 3) is shown by the offline replays only, not by this Gazebo run.
* **Landing offset, open (not fixed, analysis only):** the landings in runs 2-4 (12.2 / 32.4 / 19.2 mm) are set by the
  Locate estimate. Replay of runs 2 and 3: with the frame paired to the pose at capture time the estimate is 0.7-3 mm
  from the box; the Gazebo backend stamps a frame on arrival and projects it with the pose of the step that processes
  it, while the body still moves 0.1-0.3 m/s after "fly to" ends: ~1 cm per 30 ms of lag (fitted 40-50 ms in run 2,
  90-100 ms in run 3; the lag itself is not logged). Run 3's +8 mm y offset is not explained. Fixed in 04f247b
  (INC-2026-11-29-04), measured in run 5 below.

### Vision check run 5 (04f247b, capture-time poses + settled Locate): **PASS** (`results/claw_vision_test/20261129_095337`), dev, 1 run

| check | value | threshold |
|---|---|---|
| completed | 1 | 1 |
| landing over the box | 18.7 mm | <= 20 mm |
| secured before takeoff | 1 | 1 |
| delivered | 32.6 mm | <= 150 mm |
| touchdown | 0.225 m/s | <= 0.3 |
| tilt | 14.4 deg | <= 20 |
| grip force max | 5.0 N | <= 5.0 |
| mission time | 59.1 s | <= 150 s |

* **Camera timing, measured for the first time:** image lag (odometry time at processing minus capture stamp) n 615,
  mean 50.7 ms, p50 60 ms, max 70 ms; 6 frames skipped (no pose at the capture time); 465 reliable detections.
* **Locate:** 12.0 -> 13.45 s (the settled-hover gate waited 1.45 s; before, it ended after 0.4-0.45 s while moving).
  Estimate (1.4953, -0.0043) = **6.4 mm** from the box (the replays predicted <= 5 mm). The timing error is gone.
* **The landing is still 18.7 mm off, for a different reason (open, analysis only, nothing changed):**
  * with no position hold after "fly to" (flag `wind_hold` off), the body drifted from 1.515 back to 1.354 m while
    Locate waited, so the land-over started 141 mm from its target;
  * the landing loop (v = min(0.4, 1.0 d), descent once d < 0.1 m) reached the target (x 1.4937 at 14.70 s, z 0.49),
    then the body slid back in -x during the descent to 1.4762 (15.85 s) while the P-only loop commanded only
    +0.019 m/s; touchdown at x 1.4816, 13.7 mm short of the target;
  * all four vision runs slide 11-20 mm in -x from the descent peak to touchdown (06:28 -10.9, 06:58 -15.9, 09:05
    -14.9, 09:53 -20.3 mm). The earlier lag fits assumed touchdown = target, so they probably absorbed part of this
    slide (the measured 50-60 ms matches the 50 ms fits, not run 3's 100 ms);
  * the cause of the -x push during the descent is NOT identified (the trace has no commanded velocity or flight-node
    integrator state). Not fixed, and no threshold changed.

### Vision check run 6 (f7d5018 flight-layer trace + 52ce30a Locate hold): **PASS** (`results/claw_vision_test/20261129_111700`), dev, 1 run

| check | value | threshold |
|---|---|---|
| completed | 1 | 1 |
| landing over the box | 13.7 mm | <= 20 mm |
| secured before takeoff | 1 | 1 |
| delivered | 26.7 mm | <= 150 mm |
| touchdown | 0.223 m/s | <= 0.3 |
| tilt | 14.5 deg | <= 20 |
| mission time | 59.3 s | <= 150 s |

* Camera: lag mean 43.3 / p50 50 / max 70 ms (n 612), 9 frames skipped; Locate estimate (1.5024, -0.0018) = 3.0 mm.
* Locate hold: the body still overshot "fly to" to x 1.521 and swung back to 1.386 (the P hold, gain 1.0), then
  returned to 1.5017 and settled; the land-over started 3 mm from its target (run 5: 141 mm).
* **Landing slide root-caused (INC-2026-11-29-05, from the new trace columns):** the Gazebo multicopter plugin
  allocates thrust about base_link, but the CoM is 2.68 mm ahead of it (URDF, land pose). Equal thrusts pitch the body,
  the plugin's P-only attitude loop holds a tilt, i.e. a +x force that scales with thrust, and the flight node's velocity
  integrator carries it as a bias:
  * takeoff climb with a zero xy command: x 0 -> +104 mm, vi_x 0 -> -0.142 m/s (vi_y -0.002);
  * still in the hover only with -0.18 m/s commanded (tw_x, 14.10-14.25 s);
  * descent from the target x 1.5024: slide to 1.4731 (-29 mm, 15.15 s), swing back to 1.5135 at touchdown
    (+11.1 mm past the target). Run 5 touched down in the -x phase (-13.7 mm);
  * offline reproduction, no tuning: the numpy model with the plugin's allocation gives +94 mm takeoff drift,
    vi_x -0.140, a -7 / +11 mm descent swing, touchdown +10.8 mm; with its own true-CoM mixer all of it is 0
    (`tests/test_com_allocation.py`). The offline model never showed the slide because its mixer is "too good".
  * **Fix proposed, not applied** (needs a decision): balance the CoM over the rotor centre in robot.yaml (estimate:
    the 232 g battery ~17 mm aft, or the same moment elsewhere), and put the plugin's allocation into the offline
    mixer so the numpy model matches Gazebo. The landing control was not changed.

## Held-out claw v2 regression on the new code: **3 / 3 PASS** (`results/heldout_v2/`, tries `results/claw_mission_test/20261129_111947`, `_112150`, `_112345`)

Same committed scenario and thresholds as the first held-out v2 (code at 52ce30a: the leg-sequence fix 18fcb49, the
camera timing fix, the trace columns, the Locate hold; the camera is not used in this test).

| try | landing over the box | delivered | touchdown | tilt | time |
|---|---|---|---|---|---|
| 1 | 6.5 mm | 23.3 mm | 0.183 m/s | 14.3 deg | 62.8 s |
| 2 | 6.3 mm | 32.5 mm | 0.198 m/s | 14.1 deg | 61.8 s |
| 3 | 4.6 mm | 10.5 mm | 0.222 m/s | 14.0 deg | 60.7 s |

Mean landing over the box 5.8 mm (4.6-6.5; first held-out v2: 7.6 mm, 6.5-9.3), delivered 22.1 mm (10.5-32.5),
touchdown max 0.222 m/s. No regression. (It ran right after the vision dev run, under the GPU lock, not at night.)
