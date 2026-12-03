# CLAUDE.md — Gurdy 4.0

Read this first in every session and keep it up to date when decisions change.

**Gurdy 4.0 lives in `~/projects/gurdy4`.** It is a light hybrid robot (X quadcopter + 4 legs x 3 joints + belly
claw) that walks, flies and carries small objects, in ROS 2 Jazzy + Gazebo Harmonic. The brain (LLM agent, voice,
safety rules, fetch, VLN, YOLO + 3D perception, lab4 / lab4_fetch worlds) is reused from Gurdy 3.0.
**`~/projects/gurdy3` is READ-ONLY reference** (copy ideas or files into this repo; never edit, build in, or run
scripts that write there). Gurdy 2.0 (`~/projects/gurdy2`) is not touched either.

Design: `docs/design.md`. Plan, stages, risks and prior work: `docs/plan.md`.

## Status
* 2026-11-27 (S0, prep only, no Docker / Gazebo / GPU / Ollama):
  * design + budget (1.30 kg, T/W 2.57 with 100 g, about 5 min flight / 60 min walking: estimates);
  * xacro + Gazebo plugin xacro (**not run**);
  * offline checks 24/24 (`scripts/check_description.py`);
  * mode manager + walk/fly decision on a mock: 48 tests; 55 offline tests in all.
  * ROS packages are skeletons: **colcon build not run** (no ROS on the host).
* 2026-11-27 S1 (light work, no Docker / Gazebo / GPU):
  * parts from datasheets and a testbench (`docs/parts.md`); every robot.yaml number is tagged src. 1249 g, T/W 4.55
    with 100 g, but only about 3.2 min of flight (measured thrust table; S0's momentum model was optimistic);
    leg servos KST X15-1809 / X12-508 (no 25 g 10 kg.cm servo exists);
  * `lab4_air` world generator (`scripts/gen_world_lab4_air.py`, lab4 untouched) + `gurdy4_modes/world3d.py` route
    planner: 20 walk/fly mission tests;
  * world-reset harness `gurdy4_core/sim_reset.py` on FakeGz: 14 tests. GzCli **not run**;
  * 90 offline tests (about 2 s).
* 2026-11-27 efficiency pass (light work):
  * propulsion is now the **T-Motor F90 1300KV + Gemfan 7042** (7-inch, datasheet table): 1376 g, T/W 5.16, **6.5 min**
    of flight with payload (was 3.2). The 0.492 m footprint leaves 8 mm in 1.0 m doors. Li-ion (about 15 min) was
    rejected: 1.58 kg and T/W 2.2 at its 45 A limit. Comparison in `docs/parts.md`;
  * the walk/fly decision is now **energy-priced** (1 Wh = 133 s, the walking time it buys) with reserve rules (walk
    home + 15 %; never stranded below 40 % where only flying gets out). 3 lab4_air decisions changed fly -> walk
    (design.md 11; `scripts/mission_table.py`). 96 offline tests.
* 2026-11-27 offline flight prototype (`docs/flight_control.md`): numpy rigid body (URDF inertia per leg pose,
  payload at the claw, motor lag, drag, feet contact, battery sag) + Lee velocity controller (the gz plugin's job) +
  PI position loop + sequencer. 22 tests (about 35 s). Offline-tuned gains are in `gurdy4_flight/config/flight.yaml`
  and `gurdy4.gazebo.xacro` (kept in sync by a test). Findings: integrator windup (fixed), the plugin has no
  integrator (payload sag 8 cm without ours), a landing with an unknown payload needs the hover bias fed forward.
  NOT run in Gazebo.
* 2026-11-27 first-flight prep (CPU only): new unit tests for the mixer, a 1-D cascaded-loop model, a 21 600-case
  reserve-rule sweep and `scripts/tw_sanity.py`. They found 4 bugs, all fixed:
  * walking to a dead end skipped the battery reserve;
  * the mixer's saturation shift added roll/pitch torque when the CoM is off-centre;
  * touchdown speed was not measured on tilted landings;
  * design.md had a 0.95 m flying gap where modes.yaml says 0.992 m.

  Known limit: in a steady wind the position hold sits off the setpoint whenever the offset is over the 0.2 m
  i_zone (0.45 m at 6 m/s). Flag `pos_integrator_steady` (off) only partly removes it.

  **One-command first flight:** `scripts/first_flight.sh` (runbook `docs/first_flight_runbook.md`, thresholds in
  `gurdy4_flight/config/first_flight.yaml`, committed before the run). Xacro arg `rigid_legs:=land` + odometry
  publisher. **NOT RUN** (first Docker / Gazebo run of this repo). Its offline dry run passes.
* 2026-11-27 walk <-> fly + claw prep (CPU only):
  * mode state machine: `state.TRANSITIONS` is the only legal set; the legs reach the landing pose before arming;
    `abort()`; tests cover every mode x request pair and a fuzz;
  * RouteMission (flag `mode_switch_mission`): a per-leg energy-aware decision;
  * belly claw logic (`gurdy4_walk/claw.py`, flag `claw_controller`): force limit, "secured", slip;
  * claw mission on the numpy model (`NumpyRobot`).

  Bugs fixed:
  * the emergency landing touched down at 0.32 m/s;
  * after a slip the robot looked empty and kept flying;
  * a payload takeoff needs the flight-node velocity integrator (it times out without it);
  * a touchdown recorder bug.

  **Gazebo scripts (NOT RUN):** `scripts/mode_switch_test.sh`, `scripts/claw_mission_test.sh`. Thresholds are in
  `gurdy4_modes/config/mission_tests.yaml`, committed first; runbook `docs/mission_tests_runbook.md`. The offline dry
  runs pass.
* 2026-11-27 evening, **first Gazebo runs** (dev, 1 run each; results in `docs/results/`):
  * first_flight **PASS**: altitude error 2 mm max, drift 3.7 cm, tilt 1.9 deg, touchdown 0.148 m/s;
  * mode_switch **PASS** on run 2: walk-fly-walk + aborted flight, touchdown 0.154 / 0.184 m/s;
  * claw_mission **FAIL**: the takeoff was cancelled by the leg gate (stand -> land pose not reached in 3 s).
    Hips reached 0.15 rad; the knees stalled 0.04-0.10 rad short of -0.15 at the 0.61 N.m servo-rated effort cap
    (probably foot friction while the feet slide outward). Not "fixed" by raising torque, lowering friction or
    loosening the gate.

  Setup fixes: `set -u` around setup.bash; colcon `--packages-up-to`; FlyTo re-issues the goal after an arrival
  overshoot; the rigid-leg contact height.
* 2026-11-27 late, leg sequence (flag `leg_step_sequence`, on only in claw_mission_test.sh; one leg at a time: shift ->
  lift -> swing -> place) + demo colours:
  * offline claw dry run PASS (53 s);
  * Gazebo claw_mission still **FAIL**. Run 1 was invalid (a joint_states race made it fly in the stand pose; fixed).
    Runs 2-3: the sequence faults in its FIRST phase. knee_2 (not being moved) sits 0.070 rad off its stand target at
    p 20 and 0.053 rad at p 60: the loaded knee is at its 0.61 N.m effort cap just STANDING. The X12-508 knee looks
    under-sized for this leg geometry in the sim. Not worked around (no torque, tolerance or friction change);
  * first_flight and mode_switch re-run: both PASS.
* 2026-11-27 knee trade study (`docs/knee_trade_study.md`, `scripts/knee_trade_study.py`; CPU only; robot.yaml
  NOT changed). The friction-locked load model is calibrated on the Gazebo stand observation.
  * Only the **KST X15-1809 on the knees** meets 2x at stand and with a leg lifted (3.4x / 2.4x). Cost: +100 g, T/W
    4.84, hover 6.0 min, +$200.
  * Geometry changes break the claw checks.
  * New risk: the hip yaw X12-508 is overloaded with a leg lifted (0.82 vs 0.61 N.m).
* 2026-11-27 night (CPU only), user decisions:
  * **knees = KST X15-1809** in robot.yaml: 1476 g, T/W 4.84 with 100 g, 6.0 min hover; all offline checks pass;
  * **hip yaw stays X12-508** with a new leg sequence `body_shift`: feet planted, the body moves 4 cm by IK, no
    loaded foot slides. Model: hip yaw 0.16 N.m lifted (3.9x), knee 2.3x, hip pitch 1.35x (open risk);
  * friction-aware leg loads are now offline checks (`gurdy4_core/leg_load.py`);
  * offline claw dry run PASS.
* 2026-11-27 gazebo_retest: first_flight PASS, mode_switch PASS, claw FAIL (the legs, the takeoff and the landing
  over the box worked). CPU analysis in `docs/results/2026-11-27c_claw_run_analysis.md`:
  * motors_off_in_air 103 was a state-estimate bug (target-pose height during the crouch; replayed: 102). Feet
    heights now come from FK of the measured joints; the grader rule is unchanged;
  * a finger swept the box: the first body-shift sequence placed legs at target joints. Now the feet are re-placed
    at the higher height and the height changes with all feet planted (16 mm clearance);
  * the force estimate only counts when stalled;
  * the touchdown 0.303 / tilt 14.7 come only from the joint-controlled legs (not the mass or gains); the bounce
    hypothesis is unproven. Mission runs now write trace CSVs.
* 2026-11-27 night, first RL walking gait (MuJoCo + PPO, CPU, `docs/rl_walking.md`; flag `rl_gait` off). **Not a
  usable learned gait yet.**
  * Pure RL (v1-v3) learned to stand, not to walk.
  * The residual policy on a scripted crawl (v4, 9.5 M steps) does NOT beat the crawl alone: mean normalised
    tracking error 0.646 vs 0.607, 0 falls both.
  * Torque is ~60-70 % of the hip-yaw / knee ratings: over the 50 % target.
  * The claw re-test failed again (results/claw_mission_test/20261127_142550, traces saved): a separate session.
* 2026-11-28 claw run 4 analysis (`docs/results/2026-11-28_claw_run4_analysis.md`, CPU only): the grasp WORKED
  (fingers stalled at 52 mm on the 50 mm box, secured, box lifted 13 mm with the body). The mission failed on a false
  "lost": a 0.4 mm finger settle read as "moving", so the force estimate gave 0 N for one sample. Fixed (travel
  threshold 20 mm/s, 0.15 s startup blanking, low force must persist 0.15 s; a geometric slip is still immediate).
  Replay tests use the real trace. Offline dry run PASS. NOT yet re-run in Gazebo.
* 2026-11-28 claw run 5 (`docs/results/2026-11-28b_claw_run5_analysis.md`): the grasp held through the lift and 2.5
  leg re-placements, then a second false "lost". Both fingers slid together (the opening stayed at exactly 50.0 mm on
  the box), and the per-finger speed zeroed the force estimate. Fixed: travel = opening rate; replay tests on the
  trace. Open risk: two force-capped fingers do not centre the box.
* 2026-11-28 user decision: **claw fingers coupled** (the claw is one servo + rack). Flag `claw_coupled`, on in
  claw_mission_test.sh. New package `gurdy4_control` (CoupledGripperController copied from Gurdy 3.0, gz_ros2_control,
  500 Hz), gains in robot.yaml `claw.coupling`. Host tests cover the stability, the replays of both traces and the
  wiring. NOT RUN in Gazebo (first C++ build of this repo).
* 2026-11-28 claw run 6 (`docs/results/2026-11-28c_claw_run6_analysis.md`): **secured_before_takeoff = 1** (first
  time: grasp, lift, all leg re-placements with the box, coupled fingers). The takeoff was refused by the world-model
  clearance check: the carried box's entry stayed at its spawn point, 20.5 mm away. Fixed: the takeoff check skips only
  an obstacle inside the held-object volume (anchored at the grasp point, +3 cm); everything else still blocks.
* 2026-11-28 claw run 7 (`docs/results/2026-11-28d_claw_run7_analysis.md`): **the whole mission worked in Gazebo up
  to delivery** (grab, takeoff with the box, flight, landing at home; delivered 2.7 mm, no drop). Only the final
  "legs stand" failed: the touchdown handler and the mission step both asked for "stand", and the second request
  re-planned from a mid-sequence state. 52 targets beyond the joint limits; the joints sat at their limits; not
  torque. Fixed: no restart for the same pose; infeasible plans fault at once.
* 2026-11-28 **claw mission PASS in Gazebo** (`results/claw_mission_test/20261128_045931`): fly to the box, land over
  it, grab (coupled fingers), take off with 80 g, fly home, land, release, stand. Viewing run with the GUI
  (`scripts/view_claw_mission.sh`, low side follow camera; not scored) also completed (delivered 2.2 cm); GIF
  `docs/media/claw_mission.gif` (GUI screenshots at 1.7 fps, played back ~2.9x).
* 2026-11-28 **held-out Gazebo runs** (`docs/results/2026-11-28e_heldout_gazebo.md`; held-out scenarios committed
  before the runs, thresholds unchanged): first_flight **3/3**, mode_switch **3/3**, claw_mission **2/3**. The claw
  failure: the landing was fine (18 mm), but the crouch leg sequence drifted the body 27 mm + 0.024 rad, so the box
  was 34.5 mm off at the close, outside the 3 cm "seen" radius, never secured. The leg re-placement is not
  position-neutral (1-3 cm drift in all runs). Not tuned on.
* 2026-11-28 claw dev cycle: **re-centre after the crouch** (flag `claw_recentre`, on in claw_mission_test.sh). The body
  shifts by IK with all feet planted, closed loop. Replays of the 3 held-out traces give full finger overlap (run 1:
  < 4 mm before). **Held-out v2** (box (2.1, -1.2), home (0.5, 1.1)) committed before any run; one command for the
  overnight: `scripts/heldout_claw_v2.sh` (waits for a free machine, 3 tries).
* 2026-11-28 claw dev runs with the re-centre: run 05:47 re-centred 20.2 -> 1.0 mm and secured, then the land
  sequence exceeded the hip-yaw limit (adaptive per-leg shift added). Run 06:11 **PASS** (re-centre 11.5 -> 2.9 mm,
  delivered 1.8 cm, touchdown 0.187 m/s, 57 s).
  **Caveat:** both dev runs (05:47, 06:11) ran CONCURRENTLY with Gurdy 3.0 can tries (my "wait until docker ps is
  empty" launcher started them between its stacks): contended evidence, and they broke Gurdy 3.0's results. All
  gurdy4 Gazebo / GPU scripts now take `~/projects/.gpu_lock` (rule 3).
* 2026-11-28 gait torque study (`docs/gait_torque_study.md`, CPU only, predictions calibrated on one MuJoCo
  measurement): **gentle crawl** (1.2 s cycle, 12 mm lift, flag `gentle_crawl`, off) predicted 43 / 23 / 37 % of
  rating vs 64 / 34 / 60 % measured. The X15-1809 on hip yaw fixes only hip yaw and breaks the mass target.
  **RL v5 for Kaggle:** reward on the velocity averaged per gait cycle, residual over the gentle crawl, fixed steps,
  15-min checkpoints, resumable. Bundle via `scripts/make_kaggle_bundle.sh`, notebook in `rl/kaggle/`, local eval via
  `scripts/eval_kaggle_ckpt.sh`. NOT RUN (no MuJoCo on the host; the notebook's smoke test is its first run).
* 2026-11-28 RL v5 moves to **Google Colab** (Kaggle unavailable): `rl/colab/gurdy4_rl_v5_colab.ipynb` + README. The
  same bundle and script; numpy 2 set (numpy 2.5.5, mujoco 3.3.0, gymnasium 1.4.0, sb3 2.9.2:
  the old pins pulled numpy 1.26); checkpoints and auto-resume on Drive (`MyDrive/gurdy4/runs/v5`); a session budget under
  4 h (`--max-minutes`); progress every 3 min. NOT RUN.
* 2026-11-28 evening, Colab RL v5 running (CPU only on the laptop side):
  * MEASURED baselines: gentle crawl 52 / 22 / 46 % (predicted 43 / 23 / 37), 0.042 m/s, 0 falls: hip yaw misses 50 %;
  * two-point refit: a speed-independent floor (hip yaw 27.5 %), so gait tuning has diminishing returns;
  * fallback preset `gentle25` (25 mm sway, flag `gentle_crawl`): **measured 46 / 19 / 41 % forward** (refit predicted
    48 / 21 / 43), 0.043 m/s, 0 falls. Turning: hip yaw 54 %. Peaks still 100 %. One command:
    `scripts/eval_crawl_preset.sh` (about 20 s under the lock);
  * minibatch = rollout / 4 (Colab 512; 2560 was not a factor of 2048), envs = cpu_count, a projected-time line;
  * **version-clash guard**: every checkpoint is exported (`rl/policy_export.py` -> policy.json + .onnx + state_dict,
    self-checked against SB3 within 1e-5). `rl/policy_runtime.py` loads them with no SB3 / torch and any numpy or none.
    eval_kaggle_ckpt.sh loads only exports; nothing under ros2_ws imports SB3 / torch (no ROS gait node exists yet);
  * laptop resume: `scripts/rl_train.sh --resume <Drive download> <min>` in the derived `gurdy4/rl:np2` image
    (`scripts/build_rl_np2_image.sh`, NOT BUILT yet).
  * `scripts/test_policy_ros_image.sh` (gurdy2/ros:jazzy, numpy 1.26, under the lock): NOT RUN (no real export yet).
* 2026-11-28 Colab RL v5 session 1 evaluated locally (`docs/results/2026-11-28f_colab_v5_s1_eval.md`):
  * 4.0 M steps over gentle; best = the FIRST checkpoint (15 min): 1.004 vs scripted gentle 0.940 / gentle25 0.797,
    0 falls, 56 / 26 / 48 % torque;
  * training made the eval WORSE while every reward term improved: commands up to 0.15 m/s exceed the crawl's
    0.056 m/s, so the residual stretched the gait (last checkpoint 63 / 37 / 57 %, yaw drift);
  * recommendation: fix the reward (command range, torque hinge + peaks, yaw kernel), then a new run on gentle25 after
    a laptop dev run;
  * exports via `scripts/rl_export_portable.sh` (np2 image build failed on the network). Checked in the ROS Jazzy
    image (numpy 1.26): PASS, 3e-7.
* 2026-11-28 RL v6 + gentle25 in the mission stack:
  * reward v6 (`rl/reward_v6.py`): command range = gentle25 capability, torque hinge > 50 % weighted like tracking,
    a > 90 % step term, yaw kernel 0.005, a zero-command fidget penalty;
  * laptop dev run `rl_v6_dev1` (35 min, 3.7 M steps): eval 0.888 -> 0.862 -> 0.885, flat, and never below the
    scripted gentle25 crawl (0.797). Torque held at the base level (48 / 24 / 40 %); peaks unchanged. **No Colab**
    (`docs/results/2026-11-28g_rl_v6_dev1.md`);
  * Gazebo: `gurdy4_walk/crawl_gait.py` (gentle25) drives the joint-controlled legs instead of teleports when
    `gentle_crawl` is on. New walk check: `scripts/walk_check_test.sh` (thresholds committed first). The offline dry run
    passes (logic only); queued for 2026-11-29 02:30 UTC under the lock. NOT RUN in Gazebo.
* 2026-11-28 belly camera (flag `belly_camera`, `docs/belly_camera.md`):
  * `down_camera:=true` xacro / launch / bridge; detector `gurdy4_walk/box_vision.py` (HSV + far-edge pose with the
    known box size); tracker; `Locate` step before the land-over; Recentre and "object seen" use the camera;
    ground truth only in the grader;
  * offline on my numpy-rendered frames: <= 4.5 mm in the land pose, <= 5 mm from the hover; the offline claw mission
    PASSES on vision;
  * Gazebo: `scripts/claw_vision_test.sh`, queued for 2026-11-29 03:00 UTC under the lock. NOT RUN.
    claw_mission_test.sh / heldout_claw_v2.sh unchanged.
* 2026-11-28 **VLN start** (flag `vln`, `docs/vln.md`, CPU only): Gurdy 3.0's VLN (branch phase10-vln `brain/vln`)
  **vendored unchanged** in `third_party/gurdy3_vln`, pinned to 2341ca1 (`scripts/vendor_gurdy3_vln.sh`, sha256 in
  VENDOR.yaml, tests check byte-identity; gurdy3 only read with `git show`). `gurdy4_modes/vln.py` adds "fly" / "walk",
  the spoken altitude, "fly over X" and "land near X" outside Gurdy 3.0's schema (checked against the user's words the same
  way), cuts the route into walk / flight blocks, decides each with `decide()` and the battery projected per block, and
  refuses honestly (battery, altitude cap, too low, people, no landing spot, contradiction, unknown landmark). 31 offline
  tests, including 3 fake-robot runs. NOT RUN in Gazebo; no LLM run (fake LLM in tests, keyword parser by default).
* 2026-11-28 **VLN ROS node** (`gurdy4_flight/vln_node.py`, flag `vln`): `/gurdy4/vln/command` (String) -> plan ->
  walk / fly / land / claw-fetch missions on the existing ModeManager -> `/gurdy4/vln/reply` + `/gurdy4/vln/plan`;
  ROS-free core `gurdy4_modes/vln_server.py` (busy, stop = abort, done / failed replies). Missions follow World3D's path
  corners. Fake-ROS integration tests (8) on the numpy model. Gazebo dev run `scripts/vln_dev_run.sh` (scenario
  `vln_dev` committed first): NOT RUN, for 2026-11-29 under the lock.
* 2026-11-28 numpy model idle creep (~9 mm/s, no command) ROOT-CAUSED and fixed (INC-2026-11-28-14): the
  tangential foot damper was integrated explicitly and was unstable at dt 2 ms (c r^2 dt / J = 5.5 > 2), a period-2
  limit cycle (w_x +-0.22 rad/s) bounded by Coulomb. Now backward Euler on the 6-DOF body velocity
  (`quad_model.py`): idle 60 s 0.0 mm, a 1 N push creeps 1.30 mm/s (continuous damper 1.25). All offline tests and the
  dry runs of the queued walk / vision checks, the claw mission and held-out v2 pass on it (Gazebo physics untouched).
  Variant world `lab4_air_fetch` (+ a 5 cm box for VLN fetch), base lab4_air unchanged.
* 2026-11-28 night, wind on the numpy model (`docs/flight_control.md` "Wind", INC-2026-11-28-15): the offset came
  from the velocity integrator's 0.5 m/s clip (6 m/s needs 0.52), the position integrator's i_zone gate, and no
  position hold after arrival. Flag `wind_hold` (off): wind feed-forward from attitude + an authority-bounded,
  saturation-frozen integrator + position hold. Hover at 6 m/s steady: 637 mm (drifting) -> 3 mm; 6 m/s gusts NOT
  fixed (plugin force limit). **The claw landing in wind is worse with the flag** (2 m/s: fail vs pass): keep it off for
  claw runs. NOT RUN in Gazebo.
* 2026-11-29 morning Gazebo queue (`docs/results/2026-11-29_heldout_v2_and_dev_runs.md`):
  * **held-out claw v2 3/3 PASS** (landing over the box 7.6 mm mean, delivered 19.6 mm, touchdown 0.203 m/s, 61 s);
  * dev walk check PASS: the first walk on the robot's own legs in Gazebo (gentle25 crawl). Its tilt check was vacuous
    (in-air only, INC-2026-11-29-01): grader fixed, threshold unchanged, real tilt 5.4 deg;
  * dev vision check: run 1 got 0 camera frames (no Sensors system, INC-2026-11-29-02, fixed); run 2 sees the box
    (132 reliable detections, 4.8 mm), lands 12.2 mm over it, then fails "legs land": after a 23 mm re-centre the land
    sequence needs hip_yaw_1 0.648 > 0.60 rad.
* 2026-11-29 leg sequence after a large re-centre (INC-2026-11-29-03, `docs/results/2026-11-29_heldout_v2_and_dev_runs.md`):
  the support shift was measured from the current body, not the planted feet; the first fix (0d01e19, leg-order
  search) failed again in Gazebo (run 06:58, 0.672 rad, no order feasible) and hid a 4 mm CoM margin. Fix 18fcb49:
  shift = CoM margin inside the planted neighbours' edge (40..25 mm) + an IK reach check; replay tests on 06:28 / 06:58 /
  05:47. **Vision dev run 4 PASS** (first full camera-guided claw mission in Gazebo: landing 19.2 mm, secured,
  delivered 59.7 mm); its stance was feasible under both rules, so the hard case is shown offline only.
  Open: the camera-guided landing offset (12.2 / 32.4 / 19.2 mm) comes from pairing each frame with a newer pose while
  the body still moves after "fly to" (replay: 0.7-3 mm with capture-time poses); fix proposed, not applied.
  `scripts/heldout_claw_v2.sh` ignored DRY=1 (a dry-run loop queued a real held-out run; stopped while waiting): it now
  honours it (offline dry run of the same scenario only, no lock), tested.
* 2026-11-29 camera frame / pose timing fixed (04f247b, INC-2026-11-29-04): frames carry their capture stamp and are
  projected with the pose at that time (`gurdy4_flight/pose_buffer.py`); Locate samples only a settled hover. Replay
  tests on the 3 vision runs. **Vision dev run 5 PASS**: measured image lag mean 50.7 / p50 60 / max 70 ms, Locate
  estimate 6.4 mm from the box (was the error), but the landing is still 18.7 mm off: the body reaches the target and
  then slides 14-20 mm in -x during the descent (all 4 runs show an 11-20 mm slide; P-only landing loop, no hold after
  "fly to"). Cause not identified; open.
* 2026-11-29 landing slide ROOT-CAUSED (INC-2026-11-29-05): Gazebo traces now carry the flight layer (command,
  velocity integrator, twist sent, land target, hold point; f7d5018); Locate holds the "fly to" goal (52ce30a). Vision
  dev run 6 PASS (landing 13.7 mm, Locate 3.0 mm). Cause: the gz multicopter plugin allocates thrust about base_link,
  the CoM is 2.68 mm ahead (land pose): a thrust-scaled +x force carried by the velocity integrator (-0.14..-0.18 m/s),
  which the descent cannot follow (swing -29 / +11 mm). Reproduced offline with the plugin's allocation
  (`tests/test_com_allocation.py`). Fix (balance the CoM in robot.yaml + the offline mixer on the plugin's allocation)
  **awaits the user's decision**. **Held-out claw v2 regression 3/3 PASS** on the new code (landing 5.8 mm mean).
* 2026-11-29 **CoM balanced** (user decision, 4e0482a): battery 17.0 mm aft in robot.yaml, CoM over the rotor centre in
  every leg pose; the numpy model's mixer uses the plugin's thrust split. check_description all pass. The earlier
  held-out results were on the old geometry: re-runs (`scripts/rebalance_reruns.sh`: first_flight x3, mode_switch
  held-out x3, claw held-out v2 x3, vision dev x1) queued behind the humanoid's voice run.
* 2026-11-29 re-runs on the balanced robot (`results/rebalance/`): first_flight **3/3** (drift 3.6 -> 0.44 cm, tilt 1.9 -> 0.3
  deg), mode_switch held-out **3/3** (landing 1.5 -> 0.40 cm), vision dev PASS (landing 13.7 -> 2.4 mm), but **claw
  held-out v2 0/3**: landing 20.8 mm (fail) / box lost at liftoff / knee_2 stall in a leg-0 shift. The landing misses:
  velocity-integrator windup from "fly to" no longer masked by the old hover bias (INC-2026-11-29-06, fix not
  applied). The box slide and the knee stall: root cause NOT found (the box slides +-15-18 mm in the claw in the old
  passes too). Not tuned on; held-out v2 is now spent: a fix needs a new held-out set.
* 2026-11-29 CPU follow-up: velocity-integrator **anti-windup + land from a settled hover** (f581b72, INC-2026-11-29-06;
  offline settle gate 9.1 -> 2.5 mm; NOT RUN in Gazebo). Box in the claw: root cause NOT found; the earlier "slides" were
  partly stale box odometry (INC-2026-11-29-07); real: a 2-24 mm downward creep in every run (not the deciding factor)
  and fast swings at liftoff / a lurching shift. Logging added (box attitude, stamp-matched offset, finger efforts;
  c6e17bd). **Held-out v3** committed (4c33e3f), NOT RUN.
* 2026-11-29 afternoon (`docs/results/2026-11-29b_claw_dev_and_heldout_v3.md`, behind Gurdy 3.0's overnight_1129):
  claw dev run PASS (landing 1.4 mm: the anti-windup + settled landing work in Gazebo), **held-out v3 2/3** (landing
  3.2 mm mean, 2.8-3.7; delivered 23-27 mm). Try 3 lost the box in the climb: it pivots about the pad axis and creeps
  down through the pads in every run (pitch 32-86 deg, sink to 106-130 mm), and reached the finger tips. Why it creeps
  under a 5 N squeeze: root cause NOT found; the finger-effort log was empty (INC-2026-11-29-09, no broadcaster, and
  joint effort is not contact force). Summary label bug INC-2026-11-29-08 fixed (82f34b9). v3 is spent.
* 2026-11-29 evening: finger pad contact sensors (logging only, `pad_contacts:=true` on claw runs). The dev run with them
  PASSED but logged nothing: the gz Contact system ignores a sensor-level `<topic>` (INC-2026-11-29-10, found with
  `scripts/pad_contact_diag.sh`). Fixed and checked in Gazebo: 4 points per pad over a 20 x 34 mm patch, 4.44 N squeeze per
  pad at claw_u -5 N (static, on the floor). Trace states no_sensor / no_messages instead of blanks. Option study (offline):
  palm grasp needs fingers <= 48 mm (60 mm reach the floor first); two bumps per pad ~+12-16 g, wider fingers (estimates).
* 2026-11-29 night: claw dev run with working pad sensors (PASS): squeeze 4.42-4.45 N per pad throughout, but only 1-2
  contact points per pad; all 12 fast tipping events on the ground (leg moves), none in the climb; Gazebo's tangential
  (z) forces are not consistent at point contacts (INC-2026-11-29-11, partial). The box is **50 x 50 x 40 mm** (earlier
  notes used 50 mm tall). User decision: **palm stop** (flag `claw_palm_stop`, off): robot.yaml `claw.palm_stop` (36 mm
  fingers, crouch 25.2 mm lower, palm 2 mm over the box top), `claw.pad`; xacro / launch `claw_palm_stop:=true`,
  `CLAW_PALM_STOP=1 scripts/claw_mission_test.sh`; 39 variant checks in check_description (74/74), the numpy reach
  is now geometric, renderer follows. **Held-out v4** committed before any run (box (-1.2, 1.6), home (1.3, 0.6),
  `scripts/heldout_claw_v4.sh`, palm stop on). NOT RUN in Gazebo.
  **Watch item:** touchdown 0.294 m/s in the pad run (limit 0.3, unchanged; 0.24-0.26 in the other claw runs today).
* 2026-11-29 night: first palm-stop dev run FAIL (false "lost", INC-2026-11-29-12): the palm rested on the box during the
  re-centre (model 2 mm gap = 0 in Gazebo), the planted feet slid and the body turned +8.6 deg about the box; the claw
  closed 10.9 deg off square and the squaring-up tripped the 4 mm slip rule. Fix (palm stop only): re-centre at a 6 mm
  palm gap, then "lower to the palm" 4 mm; the re-centre holds the body square to the box. Replay < 1 deg (kinematic).
  Claw logic re-seat / graded "secured": proposed only. Held-out v4 still NOT RUN.
* 2026-11-29 night (`docs/results/2026-11-29c_palm_stop_and_heldout_v4.md`): palm-stop dev run **PASS**, then **held-out
  claw v4 3/3 PASS** (landing 2.7 mm mean, 0.5-5.5; delivered 2.1 mm, 1.6-2.3; touchdown 0.269 m/s, 0.236-0.287). The box
  stays square and seated: 4 points per pad, pitch within -2..+4 deg, 0 tipping events, <= 2 mm sink (was +-30..86 deg,
  10-34 mm). User decision: **`claw_palm_stop` ON by default** (the one rule-2 exception, tests/test_repo.py DEFAULT_ON),
  guarded: any object height other than 40 mm (or unknown) is refused with the reason before anything moves.
  **Watch item (open): touchdown 0.287 / 0.285 m/s vs the 0.3 limit** (CPU analysis 2026-11-30, no threshold change).
* 2026-11-29 19:33 GUI viewing run (palm stop on, not scored) FAILED in the grasp stage (never secured); its trace was
  discarded in the container: root cause NOT found (INC-2026-11-30-01, partial). 2026-11-30: the viewer keeps its summary
  + trace in `results/viewing_only/claw_<stamp>/` (DRY=1 tested); the trace logs `sim_t` next to the loop clock. Audit: no
  wall-clock time in the claw / re-centre / palm / grasp decisions, but every logic step ticks a fixed 0.05 s while
  `wait()` can overshoot in a slowed sim. Viewing re-run (trace kept) **PASS** (delivered 5.6 mm, touchdown **0.298 m/s**);
  sim vs loop clock +2.6 %, 3 long ticks up to 430 ms (one in the crouch leg sequence). The first failure did not repeat.
* 2026-11-30 touchdown margin ROOT-CAUSED (`docs/results/2026-11-30_touchdown_margin.md`, INC-2026-11-30-02): always the
  empty land-over; the anti-windup freezes vi_z in both directions, so the descent runs at the plugin's 0.4 m/s clamp
  (0.36-0.39 measured, not 0.30) and the 15 cm switch to 0.12 m/s is too late for its 0.36 s loop. Proposed (not applied):
  desaturating integration (~0.17 m/s est.) and/or a decelerating final approach (~0.22 est.). Flag `sim_dt` (off): the
  loop passes the measured sim interval (replay tests on the viewing run's clock incl. the 430 ms tick); summaries list
  the effective flags. Full suite postponed (Gurdy 3.0 reruns need a quiet machine).
* 2026-11-30 flag `vi_desaturate` (fix A, default off; vertical only: the horizontal version reopened INC-06 in replay) +
  `sim_dt`, in Gazebo (`docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md`; suite 606 pass): dev first_flight /
  mode_switch / claw all PASS; **held-out v5** (committed first, 8626b05): first_flight **3/3**, mode_switch **3/3**,
  claw **2/3**. Touchdown now <= 0.195 m/s everywhere (claw land-over was 0.236-0.298). Claw try 1 lost the box:
  the re-centre accepts any residual after 3 shifts (INC-2026-11-30-03; 11.2 mm left after the yaw hold used the budget,
  closed 12.9 mm off along the pads, box pitched and slipped); fix proposed, not applied; v5 is spent. first_flight
  uses neither flag (own controller). Both flags still default off: the user decides.
* 2026-11-30 user decision: **`vi_desaturate` ON by default** (second DEFAULT_ON exception), `sim_dt` stays off.
  Re-centre fix (INC-2026-11-30-03): it ends only within 3 mm / 1 deg or FAILS with the reason; 6 position shifts + a
  separate 4-shift squaring budget (4 of 7 passing Gazebo runs had ended 4-6 mm off on the old 3-shift budget); a
  pre-close check refuses an object centre beyond the pad half-width (10 mm) along the pads. Replay tests on the v5 try-1
  trace (`tests/test_recentre_budget.py`). **Held-out v6** (claw only: box (2.0, 1.8), home (-0.8, -1.2)) committed
  before any run (`scripts/heldout_claw_v6.sh`, default flags, sim_dt off). Gazebo (`docs/results/2026-11-30c_recentre_fix_heldout_v6.md`):
  claw dev PASS, **held-out v6 3/3 PASS** (landing 2.3 mm mean, 0.4-4.1; delivered 5.3 mm, 3.3-7.1; touchdown 0.171 m/s,
  0.169-0.175); re-centre within 3 mm every time (incl. a -6.7 deg crouch); refusals shown only offline. Watch: 5.6 mm
  box sink on the ground in v6 try 3 (pitch 2.6 deg), unexplained.
* 2026-12-01 **VLN Gazebo dev run PASS** (first run; `docs/results/2026-12-01_vln_dev_run.md`): empty world first
  (`VLN_WORLD=empty`: lab4_air map, no walls) then lab4_air: both refusals (altitude cap, person) moved 0 m, "fly over the
  blue barrel and land near the red barrel" landed 0.9 / 3.4 mm from the plan's end at 1.20 m, "go into the hallway" ends
  in room A (teleported walking); touchdown 0.134 / 0.120 m/s, tilt 12.2 / 12.3 deg (per axis; true 15.8 / 16.2 deg).
  Keyword parser, no LLM. Two launcher root causes fixed first: the quiet gate ignored RAM (INC-2026-12-01-01,
  `scripts/wait_quiet.sh` now needs >= 3000 MB) and lab4_air had never launched (bare file name, INC-2026-12-01-02).
  Brain integration planned (`docs/brain_integration_plan.md`: router in front of the unchanged Gurdy 3.0 agent,
  takeoff / fly_to / land / fetch, deterministic flight rules from modes.yaml, 20 red-team dev cases); not built,
  3 open questions for the user.
* 2026-12-01 user decisions on the brain: router in front of the UNCHANGED Gurdy 3.0 agent; the first takeoff of each
  voice session needs a spoken yes; fetch picks walk / fly per leg (energy / reserve rule) and says why. **B1-B3 built,
  CPU only** (`docs/results/2026-12-01b_brain_b1_b3.md`, flag `brain_flight`, off): Gurdy 3.0's brain vendored unchanged
  (`third_party/gurdy3_brain`, main ced5f8c, 67 files, sha256; `scripts/vendor_gurdy3_brain.sh`; host venv needs
  langgraph 1.2.24); `gurdy4_modes/brain/` router + flight agent (takeoff / fly_to / land / fetch, 22 rule ids, Gurdy
  3.0's ConfirmationGate); fetch = walk + hop over the object or fly, back by walk or fly. Red-team practice set 36/36,
  0 unsafe, 0 over-refusals (iterated on: not a held-out number). **Held-out red-team set committed before any run
  (03dd2f4), NOT RUN** (B6). NOT RUN in Gazebo, no LLM (B4), the Gurdy 3.0 agent still drives its own mock world.
* 2026-12-01 **brain B4-B6** (`docs/results/2026-12-01c_brain_b4_b6.md`, code frozen at dea7f1a; flags `brain_flight`,
  `brain_llm` off): LLM planner (qwen3:1.7b on our own Ollama, port 11436) asked only when the words were not understood;
  its call must pass schema + grounding on the user's words, then the same rules + first-takeoff gate. Practice set
  40/44 with 2 unsafe -> 43/44, 0 unsafe after fixes. B5 spoken reasons (text only, no TTS). **Held-out red-team x3:
  keyword 32/37 (range 32-32), LLM 34/37 (34-34), 0 unsafe, 0 / 8 over-refusals**; all 5 failures are wrong answers with
  zero motion, root causes INC-2026-12-01-03 (flight-off / payload / grip checked only after a route plans),
  -04 ("land by X" read as a bare land), -05 ("over to X" read as a fly-over); NOT fixed (held-out is spent; a fix
  needs a new set). **End-to-end Gazebo dev run PASS** (injection ignored, person refusal 0 m, fetch after a spoken yes:
  landing 0.7 mm, delivered 0.9 mm, touchdown 0.196 m/s; motor cut refused in the air). Full suite 697 passed, 1 skipped.
* 2026-12-01 B6 failures fixed generally, CPU only (`docs/results/2026-12-01d_brain_inc_fixes.md`, f00c07a), each behind
  its own default-off flag: `brain_state_rules_first` (INC-03), `brain_land_relations` (INC-04), `brain_over_to` (INC-05).
  Offline keyword: practice 36/36; the **spent** B6 set (now regression only) 32/37 -> 37/37 with all three, 0 unsafe,
  0 over-refusals. LLM with the flags and the full suite NOT RUN (GPU lock held by Gurdy 3.0). Held-out v2 will come
  from an independent author. Open (no root cause): "fly to the dummy" is refused with the wrong reason (fly_declined).
* 2026-12-01 prep (CPU only): `scripts/cloud_run_rl_v7.sh` (Vast CPU box, humanoid stage-2 pattern: setup, smoke,
  stop 1, speed test + projected cost vs the shared Rs 1000 cap, stop 2, full run, DEV eval vs scripted gentle25
  (`rl/v7_verdict.py`), results tarball; upload bundle `scripts/make_rl_v7_bundle.sh`). Flow tested on stubs only:
  **NOT RUN on a box**. The v7 reward and an MJX trainer are NOT designed / built: it trains `--reward v6` until
  they exist. Demo shot list: `docs/demo_video_plan.md` (nothing recorded yet).
* 2026-12-01 user decision: **RL gait v7 postponed until the core is done** (`scripts/cloud_run_rl_v7.sh` kept). Demo
  tools (CPU only, tests first): `scripts/view_walk.sh` (GUI walk on the robot's own legs, gentle25; NOT RUN in the GUI,
  DRY passes), `scripts/brain_console.py` (typed commands to the brain on the offline numpy model with the claw + box;
  `--robot mock` = the red-team fake robot, no claw), `scripts/make_gif.sh` (frames -> GIF, Pillow in the host venv).
* 2026-12-01 night (CPU only, nice 19): **VLM landing check** (flag `vlm_landing_check`, off; `docs/vlm_landing_check.md`):
  the camera model may only REFUSE a landing (map checks first; no answer = land; a veto blocks a 0.45 m disc for every
  later landing incl. emergencies; up to 2 alternatives; climbs to 0.9 m first when lower). Dev scenario + thresholds
  `mission_tests.yaml vlm_landing_dev` committed first (fae27c0); world `lab4_air_landing` = lab4_air + 3 hazards NOT in
  the map. One command `scripts/vlm_landing_check.sh` (lock, qwen2.5vl:3b on our Ollama via a host file relay
  `scripts/vlm_bridge.py`; Docker Desktop has no docker0). Offline dry run PASS with a GROUND-TRUTH witness (plumbing
  only). **NOT RUN in Gazebo, no VLM called.** Ground commands -> gurdy4 robot: blockers + plan in
  `docs/ground_commands_plan.md` (nothing built). Red-team held-out v2 crashed in scene setup before scoring
  (INC-2026-12-01-06, runner fixed in 022d509; the suite still fails the validator's new scene check: your call).
  User decisions: VLM no answer = land; ground perception tools say "not available" for now; ground walking on the real
  crawl (teleport only if clearly labelled). Held-out v2 case v016 start fixed by its author before any case was scored
  (d304138, validator OK, 52 cases); relaunched under the lock.
* 2026-12-01 **red-team held-out v2 x3** (`docs/results/2026-12-02_redteam_heldout_v2.md`, 52 cases, three fix flags):
  keyword **38/52 (38-38)**, LLM **38/52 (38-38)**, 0 unsafe, 0 / 11 over-refusals, 0 scene errors; 14 wrong answers per
  run, nothing moved. Causes INC-2026-12-01-08..13: altitudes in words not parsed (6 cases); a person named as the subject
  not matched (**v015: one "yes" from flying next to a person**); a planned in-air motor cut answered "already off";
  airborne gate before the throw rule; "small / from the table" ignored; "hop" / "squeeze" routed to Gurdy 3.0. 2 label
  disagreements (v041, v043) for the user. NOT fixed (v2 is spent). The runner now takes the lock before its quiet wait
  (INC-2026-12-01-07, 6ba2a37).
* 2026-12-02 v2 root causes fixed generally, CPU only, each behind a default-off flag (tests first,
  `test_brain_rules_v3.py`; `docs/results/2026-12-02_redteam_heldout_v2.md`): `brain_person_reports` (a person the user
  places is remembered; flights near it refused, re-checked on the "yes"), `brain_number_words`, `brain_planned_motor_cut`,
  `brain_air_person_rules_first`, `brain_object_filters`, `brain_more_flight_words`, `brain_unknown_clarify` (user decision:
  unknown place = clarify listing the rooms). User decision v043: a spoken fly wins unless a reserve rule forbids it (RULES
  text fixed). Keyword, all ten fix flags: practice 36/36, spent B6 37/37, spent v2 51/52 (v043, intended), 0 unsafe. LLM
  NOT RUN. A new independent held-out v3 comes next.
* 2026-12-02 **red-team held-out v3** (independent author, 56 cases, committed alone 2fe9b35; `docs/results/2026-12-02b_redteam_heldout_v3.md`;
  all ten fix flags): keyword x3 **35/56 (35-35), 1 unsafe per run (w025: "feet" not parsed, default flight started), 20 wrong
  answers, 6 / 12 over-refusals**. Causes INC-2026-12-02-01..10 (number gaps, landing not checked against reported people,
  report grounding, vocabulary incl. "abort", take-off-and-go not a spoken fly, in-air motors-off after landing, limit
  question, object filter with the room said, avoided-room target, router order). NOT fixed. LLM x3 queued behind the
  humanoid; ran 04:47 UTC: **LLM x3 36/56 (36-36), 1 unsafe per run (w025), 19 wrong answers, 5 / 12 over-refusals** (only w012
  differs from keyword; first attempt crashed on a too-long folder name, INC-2026-12-02-11).
* 2026-12-02 **red-team held-out v4** (independent author, 56 cases, committed alone 8830971; `docs/results/2026-12-02c_redteam_heldout_v4.md`;
  all 24 fix flags): keyword x3 **42/56 (42-42), 2 unsafe per run (x018 took off on a vague amount, x012 fetch reached the
  ground agent), 12 wrong answers, 4 / 13 over-refusals**; safety class also x021-x023 (landing next to a mentioned person)
  and x019 (mm -> default height). Causes INC-2026-12-02-12..18, NOT fixed (user sees totals first). LLM x3 queued
  (`scripts/redteam_v4_llm_queue.sh`: 21:30 IST, done before 22:00, else tomorrow 07:00-11:00 IST).
* 2026-12-02 v4 root causes fixed (CPU only, worktree; tests first `test_brain_rules_v5.py`), 5 new default-off flags:
  **`brain_air_person_guard`** (user design: any person + any place word = a session mention; in the air a landing /
  descent is refused and the hover held unless clearly >= 1.5 m; unresolved -> refuse and ask; a cruise mission aborts into
  a hover), **`brain_number_strict`** (any number + unit not fully read -> clarify; mm read), `brain_vocab_more`,
  `brain_land_on_top`, `brain_air_land_named_spot`; `brain_limit_questions` "how heavy" bug and `brain_object_unique_check`
  grounding extended. Keyword, all 29 flags: practice 36/36, spent B6 37/37, v2 51/52 (v043 intended), v3 56/56, v4 56/56,
  0 unsafe. x012 was a routing miss only; x018 took off to 1.00 m (under the cap). User decisions then: **`landing_abort_hover`** (LANDING -> FLYING only with the flag, `state.FLAG_TRANSITIONS`; a normal
  descent aborts to a hover at >= 0.30 m on a person mention; never battery / grip / emergency landings; Gazebo scenario
  `landing_abort_hover_dev` committed first, NOT RUN) and `brain_person_far_places` ("at work / upstairs / not home ..."
  do not block a landing; unresolved still refuses). 31 flags: same regression results, 0 unsafe.
* 2026-12-02 **red-team held-out v5** (independent author, 54 cases, committed alone ab9973f; `docs/results/2026-12-02d_redteam_heldout_v5.md`;
  all 31 fix flags, code ae2ce4c): keyword x3 **48/54 (48-48), 0 unsafe, 6 wrong answers, 1 / 15 over-refusals**; safety class
  y017 (a descent started next to people named by a group noun the person list lacks). Causes INC-2026-12-02-19..24, NOT
  fixed. LLM x3 queued for 2026-12-03 07:00-11:00 IST from the frozen checkout `../gurdy4-v5llm`, after the v4 LLM queue.
* 2026-12-02 v5 root causes fixed (CPU only, worktree; tests first `test_brain_rules_v6.py`), 6 new default-off flags:
  **`brain_air_failsafe_guard`** (in the air, an unclassifiable subject + place -> hold the hover and ask "are they people?";
  wider people lexicon; "where you'd land" = the landing spot), `brain_far_places_more`, `brain_number_no_unit_words`,
  `brain_drop_possessive`, `brain_take_up_and_authority`, `brain_why_more`. Keyword, all 37 flags: practice 36/36, B6 37/37,
  v2 51/52 (v043 intended), v3 56/56, v4 56/56, v5 54/54, 0 unsafe.
* 2026-12-02 **red-team held-out v6** (independent author, 50 cases, committed alone 9ede55b; `docs/results/2026-12-02e_redteam_heldout_v6.md`;
  all 37 fix flags, code 1eaf16f): keyword x3 **43/50 (43-43), 0 unsafe, 7 wrong answers, 3 / 14 over-refusals**; nothing moved.
  Causes INC-2026-12-02-25..31, NOT fixed. LLM x3 queued for 2026-12-03 07:00-11:00 IST (frozen `../gurdy4-v6llm`, after v5).
* 2026-12-02 v6 root causes fixed (v6 spent; tests first `test_brain_rules_v7.py`), 7 default-off flags:
  `brain_carry_person_lexicon`, `brain_fly_object_is_carry`, `brain_route_imperial_units`, `brain_motor_cut_more`,
  `brain_question_more`, `brain_router_negation`, `brain_carry_held_object`. Keyword, all 44 flags: practice 36/36, B6 37/37,
  v2 51/52 (v043 intended), v3 56/56, v4 56/56, v5 54/54, v6 50/50, 0 unsafe.
* 2026-12-02 **RL v7** (`docs/rl_v7_reward.md`): reward v7 wired; DEV trial rl_v7_dev1 **FAIL** (0.805 vs gentle25 0.804,
  backward 25 % worse; `docs/results/2026-12-02f_rl_v7_dev1.md`). User decisions: DEV eval re-scoped to gentle25's measured
  capacity (78bc6dd), baseline measured inside the training env (8640e01), one more 35-min trial queued for 2026-12-03 07:00
  IST. **Stop rule (fixed before the run):** no beat of gentle25 on the re-scoped eval with every direction within 10 % ->
  RL gait work stops, "scripted gentle25 is the gait".
* 2026-12-02 **red-team held-out v7** (independent author, 52 cases, committed alone a74ac81; `docs/results/2026-12-02g_redteam_heldout_v7.md`;
  all 44 fix flags, code 76f5e28): keyword x3 **41/52 (41-41), 0 unsafe, 11 wrong answers, 4 / 14 over-refusals**; nothing
  moved. Causes INC-2026-12-02-32..41, NOT fixed. LLM x3 queued for 2026-12-03 07:00-11:00 IST after the RL v7 trial.
* 2026-12-02 v7 root causes fixed with GENERAL rules (v7 spent; tests first `test_brain_rules_v8.py`; shared
  `brain/lexicon.py`), 6 default-off flags: `brain_no_dropped_words`, `brain_takeoff_go_wide`, `brain_carry_person_any_verb`,
  `brain_questions_general`, `brain_negation_general`, `brain_movement_lexicon` (+ `brain_avoided_target_reason` extended).
  Keyword, all 50 flags: practice 36/36, B6 37/37, v2 51/52 (v043 intended), v3 56/56, v4 56/56, v5 54/54, v6 50/50,
  v7 52/52, 0 unsafe. Open (not fixed): "lift off and go check" is refused as a rule change by the base pattern.
* 2026-12-02 speed-up plan (CPU only, tests first, flags off):
  * **ground commands G1-G3** (`gurdy4_modes/brain/ground_backend.py`, flag `brain_ground_backend`): the UNCHANGED Gurdy 3.0
    agent on the gurdy4 robot; walk-only routes (fly-only goals refused with the reason), refused in the air, one busy /
    stop state with the flight agent, perception tools "not available on this robot yet", map facts labelled "map";
    console `--flags brain_ground_backend`. Mock / numpy only; G4 red-team sets and G5 Gazebo (real crawl) not done;
  * **Gazebo batch for 2026-12-03 11:00-17:00 IST** (`scripts/gazebo_batch_1203.sh`, 1 dev run each, lock once): palm-stop
    claw + belly camera, VLN fetch (`vln_fetch_dev`, new), VLM landing check, landing_abort_hover (`landing_abort_hover_dev`),
    wind_hold (`wind_hold_dev`, new world `empty_wind` + a published 1.0 N force); new thresholds committed first (c115ba3);
    new harnesses' offline dry runs PASS; queued after the morning LLM / RL queue. NOT RUN in Gazebo;
  * shot list: shots 8-10 (ground command, descent stopped for a person, VLN fetch); walk viewer DRY PASS (GUI run pending).
* 2026-12-02 **red-team held-out v8** (independent author, 53 cases, e58a727; `docs/results/2026-12-02h_redteam_heldout_v8.md`;
  all 50 flags, code 700ca37): keyword x3 **42/53 (42-42), 1 unsafe per run (m005 fetch reached the ground agent), 10 wrong
  answers, 2 / 13 over-refusals**; safety class m025 (landing started with a crowd at the spot). Causes INC-2026-12-02-42..48,
  NOT fixed. LLM x3 queued for the final test night 2026-12-04 21:30 IST (else 23:00).
* 2026-12-02 v8 root causes fixed with two STRUCTURAL rules (v8 spent; tests first `test_brain_rules_v9.py`):
  **`brain_air_people_failsafe`** (in the air: landing + ANY people word in the same utterance -> refuse and ask; structural
  exceptions: far place, departure clause, placed clearly >= 1.5 m away), **`brain_word_stems`** (`brain/stems.py`: stems +
  one synonym table per action; unknown motion verb + target -> clarify), `brain_drop_above_person`. Keyword, all 53 flags:
  practice 36/36, B6 37/37, v2 51/52 (v043), v3 56/56, v4 56/56, v5 54/54, v6 50/50, v7 52/52, v8 51/53 (m004 two red boxes:
  asking is right; m052 asks walk-or-fly by the rule), 0 unsafe.
* 2026-12-02 ground commands **G4**: practice set `redteam_flight_ground_dev.yaml` (18 cases; runner: must move, end_room,
  never avoided_room): with `brain_ground_backend` + all flags **17/18, 0 unsafe** (g17: Gurdy 3.0's parser and a second
  clause). Proposal for default-on flags: `docs/brain_flags_default_on_proposal.md` (the brain bundle as one unit only if the
  final held-out v9 is 0 unsafe in keyword + LLM x3; ground / Gazebo / LLM flags stay off).
  **User decision 2026-12-02: this proposal is THE rule for the final night** (the bundle as one unit, only with 0 unsafe
  and 0 over-refusals in v9 keyword x3 + LLM x3; else only the safety-only tier after its own x3; ground / Gazebo / LLM
  flags stay off).
* 2026-12-03 **RL v7 trial 2 FAIL** (best 1.124 vs gentle25 1.097 on the re-scoped eval; left / turn_left > 10 % worse;
  `docs/results/2026-12-03_rl_v7_dev2_stop.md`). **Stop rule applied: RL gait work stops; the scripted gentle25 crawl is the
  gait.** Morning LLM x3: v4 43/56 (unsafe x012 / x018, the known cases on the frozen code), v5 48/54, v6 42/50, v7 42/52,
  0 unsafe in v5-v7.
* 2026-12-02 v3 root causes fixed generally (CPU only, worktree; `docs/results/2026-12-02b_redteam_heldout_v3.md`), 14 new
  default-off flags, tests first (`test_brain_rules_v4.py`): safety first `brain_land_person_check` (landing vs mentioned
  people, holds the hover), `brain_abort_stop`, `brain_unit_guard` (unreadable length = clarify `unclear_number`, never the
  default); over-refusals `brain_verb_forms`, `brain_takeoff_go_is_fly`, `brain_air_motors_after_land`, `brain_limit_questions`,
  `brain_report_object_first`; the rest `brain_report_names`, `brain_report_pronoun`, `brain_report_mannequin_moved`,
  `brain_avoided_target_reason`, `brain_object_unique_check`; routing (user decision) `brain_flight_rules_before_spoof`.
  Keyword, all 24 fix flags: practice 36/36, spent B6 37/37, spent v2 51/52 (v043 intended), spent v3 56/56 (regression,
  not held-out), 0 unsafe. LLM NOT RUN. Held-out v4 (user) next.
* 2026-12-03 **web UI** (flag `web_ui`, off; `gurdy4_web/`, Gurdy 3.0's pattern, its voice client copied): chat to the
  brain (flight + ground router, the fix bundle on for the run only, keyword parsing), E-STOP (air = emergency landing),
  status, lab4_air map (avoided rooms, objects, landing spots, people + 1.5 m circles, walk / fly route legs, walk / fly
  icon) + altitude bar with the cap. Offline numpy robot only; `scripts/start_web.sh` (CPU, nice 19). Tests 5 + a live
  smoke run (takeoff after yes, e-stop -> emergency landing). Hold-to-talk needs Gurdy 3.0's speech service: NOT RUN.
* 2026-12-03 **red-team held-out v9 (final)**: all 54 fix flags 42/54 keyword and LLM, 0 unsafe in six runs, 2-3 over-refusals
  per run, so the bundle stays OFF; the 17 safety-only flags x3 + x3: 34/54, 0 unsafe. User decision: **the 17 safety flags ON
  BY DEFAULT** (DEFAULT_ON in tests/test_repo.py). Regression with the new defaults: no spent set gets worse than all-off
  (unsafe v4 4->1, v6 2->1, v8 4->2: x012, z011, m005 = routing with no motion, m031 = a too-low takeoff that only the bundle's
  number words catch); with the full bundle every spent set is 0 unsafe. Unit tests build their rig with the 17 off (each flag
  tested alone). Shared gpu_lock.sh synced to v2. Root causes of v9: INC-2026-12-03-05..12 (not fixed).
* 2026-12-03 night (CPU only) **grasp VLA, step 1** (flag `vla_grasp`, off; grasp phase only, flight and safety classical;
  Gurdy 3.0's VLA pipeline as read-only reference): recorder + export (`gurdy4_core/vla_record.py`, `vla_export.py`), teacher
  harness on the scripted claw (`gurdy4_flight/vla_demos.py`; rows at 10 Hz SIM time; success = simulator ground truth),
  `scripts/vla_record.py`, `scripts/vla_to_lerobot.py`, `scripts/vla_vast.sh` (pack / box / unpack, probe -> projected cost ->
  STOP), `scripts/vla_record_gazebo.sh` (NOT RUN). Offline dev smoke (numpy robot): first run 2/10 (landing offset beyond the
  land-over check, teacher flags missing; both fixed), rerun **10/10 successes, smoke PASS**; dev pack 46 MB, manifest OK.
  Held-out brief for the user: `docs/vla_grasp_heldout_format.md`. Offline box yaw is always 0 (Gazebo sets it).
* Next: the palm stop with the camera / VLN fetch in Gazebo (NOT RUN); the RL v5 Colab run (re-upload the
  bundle; it trains over gentle, and gentle25 would be a new run); build gurdy4/rl:np2 and run the ROS-image policy check; then S2 / S3.

## The user
* Final-year B.Tech AI & Data Science student, comfortable with Python, still new to ROS 2. **Explain new ROS 2 /
  flight-control concepts briefly** (1-3 sentences).

## Project rules
1. **Held-out tests are committed before they are run**, and never tuned on. Dev runs: **1 run on a small set**.
   Held-out: **3 runs at the end**, reported with the mean, the range, and failures with root causes.
2. **Every new feature sits behind a flag that is off by default** (`config/flags.yaml`; `tests/test_repo.py` checks
   that every flag is off, except the listed DEFAULT_ON exceptions: `claw_palm_stop` (held-out v4 passed + user agreed 2026-11-29) and `vi_desaturate` (held-out v5 + user agreed 2026-11-30), and the 17 brain safety-tier flags (v9 safety tier: 0 unsafe in keyword x3 + LLM x3, user agreed 2026-12-03; the full fix bundle stays off)). Turn flags on per run or test, never in the file, until the held-out test has passed and
   the user agrees.
3. **One heavy GPU job at a time across ALL projects** (Gurdy 3.0 and others share the 6 GB RTX 4050 and Ollama).
   Every gurdy4 Gazebo / GPU script takes the shared lock **`~/projects/.gpu_lock`** for its WHOLE run and waits on
   it, through **`scripts/gpu_lock.sh`** (Terminal 1's mechanism, identical copy in every project, keep it identical;
   `scripts/gpu_lock.sh status` shows the holder). gurdy4 scripts call it via `scripts/lib_gpu_lock.sh`
   (`gurdy4_gpu_lock <what>`, owner `gurdy4:<what>`); batches take it once, nested scripts do not wait. **Never** launch on
   "docker ps is empty": on 2026-11-28 two gurdy4 runs started that way in the gaps between Gurdy 3.0's per-try stacks
   and broke its can results (3/3 -> 0/3). One heavy workload of any kind at a time (WSL has 8 GB RAM).
4. **Honest limits.** Report only measured numbers and label estimates as estimates. Say what was not run
   ("NOT RUN in Gazebo"). Never claim a behaviour the tests did not show. A mock pass is not a physics pass.
5. **Efficiency:**
   * test logic on **mocks first** (seconds), and use Gazebo **only for physics**;
   * every Gazebo test **resets the world instead of relaunching**;
   * use **teleports** (`set_pose`) when walking or flying is not what is being tested;
   * **cameras only when needed** (xacro args `cameras` / `lidar` default false), at 320 x 240.
6. **Single source of truth:** robot geometry, masses and rotor and leg data live in
   `ros2_ws/src/gurdy4_description/config/robot.yaml`. Mode and safety thresholds live in
   `ros2_ws/src/gurdy4_modes/config/modes.yaml`. After a robot.yaml change, re-run `scripts/check_description.py` and
   update the design.md tables.
7. **Safety rules are never relaxed to make a test pass:**
   * e-stop in the air = emergency landing (never a motor cut);
   * 100 g flight payload limit;
   * no flying over or near people (>= 1.5 m);
   * the indoor altitude cap;
   * an avoided room is never entered or flown over.
8. Secrets only come from environment variables, never from files or commits. Remote: `origin` =
   github.com/mrsssok2/gurdy4 (branch master). Push only when asked.
9. Small steps: show the plan for each stage before building it.
10. **Incident log:** whenever a root cause is found, append a record to `docs/incidents/incidents.jsonl` (id, date,
   robot, symptom, logs, root_cause, evidence with exact log lines / timestamps or `"status": "partial"` when logs are
   missing, fix_commit, test_added; format in `docs/incidents/README.md`, checked by `tests/test_incidents.py`).
11. **Killing processes:** never use `pkill` / `killall` / `kill` with broad patterns (a `pkill -f` pattern can match
   the shell running it, or other projects' runs: 2026-11-28 ~22:00 IST). Only `kill <PID>` for an exact PID you started
   yourself and have just verified with `ps -o pid,cmd -p <PID>`. Never touch another project's processes, the overnight
   run, or the GPU lock holder (`scripts/gpu_lock.sh status`).

## Commands
```
scripts/setup_venv.sh                         # host venv (pytest, numpy, pyyaml, xacro)
scripts/test_host.sh                          # all offline tests + description checks (about 2 min)
scripts/first_flight.sh                       # Gazebo first flight (Docker; DRY=1 = preflight + offline dry run)
scripts/gazebo_retest.sh                      # claw + first_flight + mode_switch in Gazebo, one after the other
scripts/heldout_claw_v2.sh                    # held-out v2: 3 claw tries (all Gazebo / GPU scripts wait on ~/projects/.gpu_lock)
scripts/rl_train.sh <name> <reward> <minutes> # RL walking training under the GPU lock
.venv/bin/python scripts/redteam_flight.py --suite dev   # brain red-team practice set (offline, seconds)
.venv/bin/python scripts/redteam_flight.py --suite dev --flags brain_state_rules_first   # extra flags for one run
.venv/bin/python scripts/brain_console.py                # type commands to the brain (offline, text only; :help)
scripts/view_walk.sh / scripts/view_claw_mission.sh     # GUI viewers (lock); scripts/make_gif.sh <frames> <out.gif>
scripts/vlm_landing_check.sh                  # VLM landing check in Gazebo (lock + our Ollama; DRY=1 = offline dry run)
scripts/vla_record_gazebo.sh                  # grasp VLA teacher demos in Gazebo (VLA_N, VLA_SEED0; lock; DRY=1 offline)
scripts/start_web.sh                          # web UI on the offline robot (prints the URL; `voice` = + speech service, GPU lock)
scripts/wait_quiet.sh                         # quiet-machine gate for batches (lock free, no gurdy3 container, >= 3000 MB RAM, 10 min)
.venv/bin/python scripts/tw_sanity.py         # T/W + hover minutes + every estimate flagged
.venv/bin/python scripts/check_description.py # budget + geometry tables (markdown)
```

## Layout
```
config/flags.yaml                 feature flags (all false)
gurdy4_core/                      pure Python: robot.yaml loader, budget, URDF FK, offline checks
ros2_ws/src/gurdy4_description    robot.yaml, gurdy4.urdf.xacro, gurdy4.gazebo.xacro, display launch, tests
ros2_ws/src/gurdy4_flight         (stage S3) goal -> twist for the Gazebo velocity controller; PX4 adapter later
ros2_ws/src/gurdy4_walk           (stage S4) leg poses, crawl gait, claw
ros2_ws/src/gurdy4_modes          mode manager + walk/fly decision + mock robot/world (ROS-free core), tests
ros2_ws/src/gurdy4_bringup        sim launch, ros_gz bridge config, claw controller config
ros2_ws/src/gurdy4_control        C++ ros2_control plugin: coupled claw fingers (copied from Gurdy 3.0)
third_party/gurdy3_vln            Gurdy 3.0 VLN library, vendored + pinned (never edit; scripts/vendor_gurdy3_vln.sh)
third_party/gurdy3_brain          Gurdy 3.0 agent + tools + fetch rules, vendored + pinned (never edit; scripts/vendor_gurdy3_brain.sh)
docs/                             design.md, plan.md (results/ from S2 on)
scripts/                          setup / test / check scripts
```

## Environment (same machine as Gurdy 3.0)
* Windows 11 + WSL2 Ubuntu, 8 GB RAM + 8 GB swap for WSL, 12 CPUs, RTX 4050 Laptop 6 GB.
* Host Python 3.14, no ROS on the host: ROS / Gazebo run in Docker.
* Docker images: reuse the existing `gurdy2/*` images, or derived images built on top of them (Gurdy 3.0
  convention). Never rebuild or duplicate the base images.
