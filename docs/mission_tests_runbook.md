# Mission tests runbook: walk <-> fly switching and the belly-claw pick-up (Gazebo)

**Status (2026-11-27, written before any run):** neither test has run in Gazebo. Both pass their **offline dry run**
(the same scenario, mission code and grader on the numpy flight model, `--offline`). That checks the logic, not the
physics. Gazebo has not run for this repo yet (see `first_flight_runbook.md`). Run the first flight first: if it
fails, these will too.

## The two commands

```
cd ~/projects/gurdy4 && scripts/mode_switch_test.sh
cd ~/projects/gurdy4 && scripts/claw_mission_test.sh
```

Run them one at a time (one heavy workload). Each takes about 5-10 min. Results go to
`results/<test>/<UTC stamp>/summary.md`.
* Exit codes: 0 PASS, 1 FAIL, 2 setup error, 3 preflight refused.
* `DRY=1`: preflight and the offline dry run only, no Docker.
* `FORCE=1`: skip the busy checks. The RAM check (>= 1500 MB) is never skipped.

Thresholds: `ros2_ws/src/gurdy4_modes/config/mission_tests.yaml`, committed before any run. Do not loosen a threshold
after a result; change it in its own commit with the reason. Dev runs are 1 run each.

## What each test does

**mode_switch** (rigid land-pose legs, `rigid_legs:=land`):
1. **Route:** walk 1 m -> fly 3 m over a "trench" (no walking path) -> walk 1 m. The energy-aware decision picks the
   mode per leg, using the battery at the start of that leg. Each flown leg goes:
   * stop, then wait for a stable stance;
   * legs to the landing pose, and only then arm;
   * take off, fly, land at the goal, stand.
   Expected decisions: walk, fly, walk. Expected mode sequence: the 8 transitions in the yaml.
2. **Abort** (after a teleport reset): the flight is aborted at y > 1 m. Expected: emergency descent, then landed
   and disarmed; the motors are never off in the air.

**claw_mission** (`joint_ctrl:=true`: gz JointPositionController on 12 leg joints and 2 fingers; finger effort
limit = the 5 N servo rating):
* fly to a 50 x 50 x 40 mm, 80 g box at (1.5, 0) and land over it (flag `straddle_grasp`: the object must sit
  between the feet and under the open claw: <= 6 cm radius, <= 4.4 cm tall, landing within 3 cm of its centre);
* crouch, close until **secured**: the fingers stalled before fully closed, squeeze >= 2 N, object seen, for 0.3 s;
* legs to the landing pose (the takeoff is still refused unless payload <= 100 g, `carry_in_flight` is on and the
  grip is confirmed);
* take off, fly back, land, release (only on the ground with the motors disarmed), stand.

## Pass thresholds (summary)

| check | mode_switch | claw | offline dry run |
|---|---|---|---|
| sequence completed / decisions / modes as expected | yes | completed | yes |
| landing offset | <= 0.15 m | over the box <= 0.02 m | 0.008 m / 0.004 m |
| final position / delivered object | <= 0.15 m | <= 0.15 m | 0.048 m / 0.008 m |
| touchdown speed (fastest descent in the last 5 cm) | <= 0.30 m/s | <= 0.30 m/s | 0.12 (abort 0.20) / 0.13 m/s |
| max tilt in the air | <= 20 deg | <= 20 deg | 12.2 deg (the 2 m/s^2 accel limit alone gives 11.5) |
| grip force | | <= 5.0 N | 5.0 N |
| secured before the takeoff with the object | | yes | yes |
| object away from the claw while airborne | | 0 samples | 0 |
| motors off while airborne / illegal transitions | 0 / 0 | 0 / 0 | 0 / 0 |
| mission time / battery used | <= 150 s / <= 15 % | <= 150 s | 31 s, 2.3 % / 22.5 s |

## Stand-ins in the Gazebo run (honest limits)

* **Walking is a teleport.** No gait exists yet (stage S4). The manager still goes WALKING with all its walk checks.
* **Feet contact is estimated** from the height above this pose's standing height (< 1 cm, |vz| < 0.1 m/s). There is
  no contact sensor.
* **Battery is simulated** from the budget powers; Gazebo has none.
* **"Object seen" is ground truth** (the box odometry): the cameras are off. The real down-camera check is not tested.
* **The grasp is friction only** (5 N squeeze, mu 1.0 on the box). There is no attach plugin. If the box slips in
  Gazebo, the grader reports it (dropped / lost). Do not hide it with an attach joint without saying so.
* **Leg and finger gains are first guesses** (p 20 / 10 N.m/rad for the legs, 500 N/m for the fingers). The crouch has
  never been simulated with load.
* The flight-node **velocity integrator** (ki 1.5 /s) runs in the test backend. Without it, the takeoff with the box
  fails offline.

## If it fails

| symptom | likely cause | look at |
|---|---|---|
| exit 2: build / odometry / box spawn | setup (first Gazebo run) | `build.log`, `launch.log`, `topics.txt`, `spawn_box.log` |
| exit 2: "set_pose failed" | the gz service name differs (world name, not `empty`) | `gz service -l` |
| decisions or modes differ | the decision used a different battery %, or a refusal | `summary.json` -> episode log |
| a walk leg times out | the teleport did not move the robot (spawn z, or contacts settle slowly) | the `x`, `y` lines |
| legs never reach crouch (claw) | JointPositionController gains / effort too low for the body weight | `/gurdy4/joint_states` |
| exit 2 `BUILD FAILED` in gurdy4_control | the C++ controller (first build; needs controller_interface in the image) | `build.log` |
| "claw open" times out at the start | claw_controller not active (spawner / gz_ros2_control), so the fingers get no effort | `launch.log`: spawner, controller_manager |
| claw "fault" / "empty" | landed > 20 mm off, the fingers are too soft, or the box was pushed while landing | the landing offset check; box odometry |
| takeoff refused with the box | the grip was not confirmed (force estimate < 2 N) | finger joint positions vs commands |
| tilt over 20 deg | gains vs the Gazebo inertia (legs revolute now) | the first flight result |

One change per run.
