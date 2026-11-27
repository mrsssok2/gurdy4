# First flight runbook (Gazebo, hover 1 m for 10 s)

**Status (2026-11-27, written before any run):** nothing here has run in Gazebo. This is also the **first time this
repo runs in Docker / Gazebo at all** (stage S2 was skipped): colcon build, the xacro in Gazebo, the plugin XML, the
bridge and the spawn are all untested. Expect the first failure to be a setup problem, not flight control. The same
mission code passes the offline dry run (numpy model, `--offline`). That is a logic check, not a physics result.

## The one command

```
cd ~/projects/gurdy4 && scripts/first_flight.sh
```

It takes about 3-6 min; the first colcon build is the slow part. Results go to `results/first_flight/<UTC stamp>/`.
Read `summary.md` first.

| exit | meaning |
|---|---|
| 0 | **PASS**: every check below held |
| 1 | **FAIL**: it flew, but a threshold was missed or an abort fired (see `summary.md`) |
| 2 | error: it never hovered (build, xacro, spawn, plugin or bridge problem; see the troubleshooting table) |
| 3 | preflight refused (RAM, another job running, no image, or the offline dry run failed) |

Variants: `DRY=1 scripts/first_flight.sh` runs the preflight and the offline dry run only (no Docker).
`FORCE=1 ...` skips the "another container / GPU job is running" check; it never skips the RAM check.

## What happens

1. **Preflight (host):**
   * at least **1500 MB** of `free -m` available, otherwise it stops;
   * no running containers and no GPU compute process (CLAUDE.md rule 3: the YOLO run must be finished);
   * the image `gurdy2/ros:jazzy` exists (it is reused, never rebuilt);
   * the offline dry run passes.
2. **Container** (`scripts/first_flight_inside.sh`, headless, CPU only, no cameras, no lidar):
   * `colcon build` of gurdy4_description and gurdy4_bringup;
   * xacro with `rigid_legs:=land`. The 12 leg joints are fixed in the land pose, because no leg controller exists
     yet and free joints would fold;
   * `ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf rigid_legs:=land spawn_z:=0.18`;
   * wait up to 90 s for `/gurdy4/odom`.
3. **Mission** (`scripts/first_flight.py` -> `gurdy4_flight/first_flight.py`, 50 Hz on sim time):

| phase | what | exits when |
|---|---|---|
| wait_odom | robot standing, speed < 0.02 m/s | still for 1 s: the takeoff point is recorded (error after 30 s) |
| arm | enable = true, zero twist | 1 s |
| climb | climb at 0.4 m/s, hold x/y/yaw | z >= 0.95 m (abort if not reached in 15 s) |
| settle | PI position hold at (x0, y0, 1.0 m) | 3 s |
| **hover** | same hold: **the measured window** | 10 s |
| land | descend at -0.3 m/s, then -0.12 m/s in the last 0.15 m (hover bias fed forward) | z <= start + 2 cm and \|vz\| < 0.1 m/s for 0.3 s |
| disarm | enable = false, zero twist | 2 s, then done |

   Twist commands are in the heading frame, the frame the plugin expects (the S3 check confirms this). Velocity is
   differentiated from the odometry pose, so the odometry twist frame does not matter. Altitudes are base_link
   heights above the floor; the robot stands at 0.164 m.

The flag `flight_enabled` stays off in `config/flags.yaml`. `--enable-flight` turns it on for this run only.

## Pass thresholds (`ros2_ws/src/gurdy4_flight/config/first_flight.yaml`)

These are committed **before** the first run. Do not loosen them after seeing a result (CLAUDE.md rule 1). If one
turns out to be wrong, say so, change it in a separate commit, and re-run.

| check | threshold | why | offline dry run |
|---|---|---|---|
| sequence completed | all phases, no abort | the whole cycle works, ending disarmed on the ground | yes |
| altitude error, max over the 10 s window | <= 0.10 m | 10 % of the 1 m hover height | 0.004 m |
| altitude error, RMS over the window | <= 0.05 m | the S3 target is +-5 cm | 0.002 m |
| horizontal drift, max over the window | <= 0.20 m | looser than S3 (+-5 cm): first flight, untuned Gazebo, plugin velocity noise 0.05 m/s | 0.007 m |
| max tilt, whole flight | <= 15 deg | a hover needs a few degrees; more means oscillation or a wrong mixer sign | 0.5 deg |
| touchdown speed (fastest descent in the last 5 cm) | <= 0.30 m/s | the landing rule (design.md 3.2) | 0.12 m/s |
| landing offset from the takeoff point | <= 0.30 m | holds position while landing | 0.005 m |

**Aborts** (in the air: emergency descent at -0.3, then -0.2 m/s; **never a motor cut**; result = FAIL):
z > 1.6 m (the indoor cap 1.5 m + margin), tilt > 35 deg, more than 1.0 m from the takeoff point, the 90 s total
timeout, or odometry stale for 2 s of wall time. A 300 s wall-clock limit in the node and a 15 min limit on the
container catch hangs. Every exit path sends enable = false.

## If it fails

| symptom | most likely cause | look at / try |
|---|---|---|
| exit 2, `BUILD FAILED` | package.xml / CMake never built before | `build.log` |
| exit 2, `XACRO FAILED` | Jazzy xacro differs from the host xacro | `xacro.log` |
| exit 2, `NO ODOMETRY` | the robot did not spawn, the odometry plugin name is wrong, or the bridge failed | `launch.log`, `topics.txt`; `gz topic -l` inside the container |
| never leaves the ground (climb timeout) | enable not received (topic name), the motor model gets no speed commands, or the plugin gain normalisation differs (flight_control.md 7.1) | `gz topic -e -t /gurdy4/enable`; `/gurdy4/command/motor_speed`; plugin source |
| flips at takeoff (tilt abort) | a rotor spin direction or rotor order mismatch between the motor model and `rotorConfiguration` | `test_gazebo_rotor_directions_match_the_mixer` checks the xacro; check gz's sign convention |
| shoots up / altitude abort | the twist is read in a different frame, or the velocity gain is too high | halve `velocityGain`; check the twist frame |
| hovers but drifts > 0.2 m | heading-frame vs world-frame twist, or yaw drift | the `yaw` column in `flight_log.csv` |
| oscillates (tilt 10-35 deg, ringing) | attitude / rate gains vs the Gazebo inertia (and the rigid-leg lumped inertia) | halve `attitudeGain` and `angularRateGain`, one change per run |
| lands hard (> 0.3 m/s) | thrust lag in Gazebo, or the descent bias | the `vz` column in the last 0.3 s |

One change per run, and log every run in plan.md S3 (dev runs: one run each).

## After a PASS

* Copy `summary.md` into `docs/results/` and commit it with the thresholds unchanged.
* Next, per `docs/flight_control.md` section 7: hover 30 s at +-5 cm, then the other offline scenarios as Gazebo
  episodes with world resets, not relaunches.
