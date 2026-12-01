# Gurdy 4.0 — plan

Stages with time estimates, the resource each one needs, held-out tests, risks and prior work. The design is in
`docs/design.md`. Project rules are in `CLAUDE.md`. Every new feature ships behind a default-off flag in
`config/flags.yaml`.

Estimates are **working days of focused work**. They are guesses based on how fast Gurdy 3.0's phases went, not
commitments. "Host" means the venv and mocks only (seconds). "Gazebo" means a CPU physics run in the ROS container.
"GPU" means YOLO / Ollama / VLM, one heavy GPU job at a time across all projects.

## Stages

| stage | what | needs | estimate | done when |
|---|---|---|---|---|
| **S0** (2026-11-27) | design, budget, xacro, offline checks, mode manager + decision on mocks, repo rules | host | 1 day | 55 offline tests pass; description checks 24/24. **Done.** |
| **S1** (2026-11-27) | parts from datasheets / testbench (`docs/parts.md`), budget re-run with a measured thrust table; `lab4_air` world + 3D route planner + walk/fly tests; world-reset harness on a fake Gazebo | host | 0.5 | 1249 g, T/W 4.55, all checks pass; 90 offline tests. **Done** (flight time 3.2 min: see the risks) |
| S1b | efficient-hover motor + prop (thrust stand when parts are bought); bigger battery once a datasheet weight is found | hardware | — | flight time >= 5 min with T/W >= 2 |
| S2 | ROS container (derived image on top of the reused Gurdy images): colcon build, check_urdf, RViz, spawn on empty + `lab4_air`; **GzCli backend of the reset harness** (pose read-back, model-only reset, respawn), measure the ladder timings and one relaunch | Gazebo (CPU) | 1.5 | the robot stands in Gazebo; teleport <= 1.5 s, model reset <= 3 s, respawn <= 8 s measured; 0 relaunches in a 10-episode dev set |
| S3 | **hover + velocity flight**: MulticopterMotorModel + VelocityControl, gurdy4_flight goal->twist node (port `control.PositionLoop` + the sequencer), takeoff / hover / land by teleport-reset episodes; start from the offline gains and the day-1 checklist in `docs/flight_control.md` | Gazebo | 1.5-2 (was 2-3: the logic and gains are done offline) | hover +-5 cm for 30 s; 10/10 takeoff -> 1 m move -> land on a dev set |
| S4 | **legs**: gz_ros2_control, poses (stand / crouch / land / tuck), crawl gait (scripted IK), stance stability | Gazebo | 3 | walks 2 m at >= 0.07 m/s, 0 falls in 5 dev runs |
| S5 | **mode manager in ROS**: the RosBackend uses the same calls as MockRobot; the real stance / touchdown detection (contacts, IMU) | Gazebo | 2 | the mock test list re-run as Gazebo episodes: takeoff only from a stable stance, clear-ground landing, battery-triggered emergency landing (simulated battery), payload refusal, fast-switch refusal |
| S6 | **claw + carrying**: grasp a lab4_fetch object walking (crouch), grip confirmation, takeoff with 60 g, carry, land, release; straddle-grasp behind its flag | Gazebo (+ GPU for YOLO only if the camera test needs it) | 3 | 5/5 dev grasps; carried flight with a stable hover |
| S7 | **brain integration**: Gurdy 3.0 agent tools `fly_to`, `land`, `takeoff`, walk / fly reasons in the replies; flight language-safety rules + red-team cases; mock first (incl. Ollama-free fake LLM) | host -> GPU (Ollama) | 3 | offline agent suites unchanged; the flight safety suite (committed before the run) passes |
| S8 | **walk vs fly in missions**: `decide()` fed from the VLN world (door widths, object heights, mannequins); lab4 A->D style missions | host -> Gazebo | 2 | DEV mock e2e; then a Gazebo dev set of 1 run |
| S9 | **VLN 3D** (flag `vln_3d`): schema + validator checks (MODE_ADDED / DROPPED, OVER_UNSAID, ALTITUDE, NO_LANDING_SPOT), waypoints with z + mode, executor transitions; aerial landmark search | host -> Gazebo -> GPU | 4 | the DEV set on the mock (oracle + e2e), then the held-out set |
| S10 | **held-out evaluation**: fetch-by-voice with walk / fly, VLN-3D, flight safety; **3 runs**, results with failures + root causes | Gazebo + GPU (one at a time) | 2 | a results doc with real measured numbers |
| later | PX4 SITL (flag `px4_sitl`); VLM questions from above; trot gait / RL gait; hardware | Gazebo / GPU | — | — |

Total S1-S10: about 23-25 working days.

**Test discipline.** Dev runs are 1 run on small sets. Held-out sets are committed **before** their first run, are
never tuned on, and are run 3 times at the end. Every Gazebo test resets the world instead of relaunching, uses
teleports whenever walking or flying is not what is being tested, and turns on cameras only when it needs them.

## Roadmap notes (user, 2026-11-29; notes only, no work started)

**Core (before 2026-12-10):**
* the VLN Gazebo dev run (`scripts/vln_dev_run.sh`, NOT RUN so far) + a held-out VLN test;
* a VLM as a **checked second witness**, reusing Gurdy 3.0's design and its Ollama models:
  * (a) a landing-site safety check from the belly camera before every landing (people / clutter / slope / water),
    cross-checked against depth and the map. It can only **refuse** a landing, never force one;
  * (b) "what do you see from above" answers, built only from checked fields;
  * held-out tests committed first.

**Upgrades (after the core):**
1. an RL flight + landing controller on MuJoCo MJX, randomised over wind / gusts, payload, CoM offset, box swing and
   sensor lag. Held-out landing tests first; it must beat the current controller. Colab free tier for debug / smoke
   runs; RunPod A100 only after showing the user the measured hours + the rupee cost (shared cap ₹1000);
2. "brain + reflexes": the VLM / VLN picks WHERE ("land next to the red box", a safe spot), the RL policy executes HOW;
3. RL walking gait v7 on MJX with a torque-aware reward; it must beat gentle25;
4. optional bonus: a VLA for the claw, only if time allows.

The safety rules (altitude cap, >= 1.5 m from people, e-stop = emergency landing) stay enforced **outside** any
learned policy.

## What is left (2026-11-30)

**Done and measured in Gazebo:**
* first flight; walk <-> fly switching (teleported walking legs); the crawl gait on its own legs (walk check, headless);
* the claw mission: held-out v2 / v4 / v6 3/3, with the palm stop and the re-centre fix; the camera-guided claw
  (vision dev runs);
* `vi_desaturate` touchdown <= 0.2 m/s; held-out v5 for first_flight / mode_switch 3/3.

**Core, before 2026-12-10** (in this order; every Gazebo item is a dev run first, then a held-out set committed before
it runs):
1. **VLN in Gazebo:** dev run **PASS** 2026-12-01 in the empty world and in lab4_air (`docs/results/2026-12-01_vln_dev_run.md`;
   keyword parser, teleported walking). Left: a held-out VLN set (committed first) x3; VLN fetch in `lab4_air_fetch` NOT RUN.
   Then a held-out VLN set x3.
2. **VLM second witness** (not started): (a) a landing-site check from the belly camera before every landing, which can
   only REFUSE, cross-checked with depth / the map; (b) "what do you see from above" built from checked fields only.
   Reuse Gurdy 3.0's design and its Ollama models (GPU: one job at a time). Held-out tests first.
3. **Brain integration (S7)** (`docs/brain_integration_plan.md`): B1-B6 done 2026-12-01 (`docs/results/2026-12-01b_brain_b1_b3.md`, `docs/results/2026-12-01c_brain_b4_b6.md`): held-out red-team x3 keyword 32/37, qwen3:1.7b 34/37, 0 unsafe; end-to-end Gazebo dev run PASS; open: INC-2026-12-01-03..05 (wrong answers, no motion), a new held-out set, ground-command adapter, TTS / ASR: Gurdy 3.0 agent tools `takeoff` / `fly_to` / `land` / fetch, walk / fly
   reasons in replies, flight language-safety rules + red-team cases; fake LLM offline first, then Ollama.
4. **End-to-end held-out (S10):** fetch-by-voice with walk / fly, VLN-3D, flight safety; 3 runs, results doc.
5. **Demo video** (`docs/demo_video_runbook.md`): Option A (works today) or Option B (walk -> fly in one take: needs a
   demo mission + one GUI dev run; a walk -> takeoff has never run in Gazebo).

Smaller core gaps:
* the palm stop + belly camera together (NOT RUN);
* walking with the real crawl inside missions (mode_switch / claw / VLN use teleported walking);
* the claw mission in lab4_air (NOT RUN).

Watch items: the box sinking in the claw on the ground (5.6 mm in v6 try 3, unexplained); INC-2026-11-30-01 (the GUI
viewer's first failure, partial); `sim_dt` (built, off; GUI runs slow the sim).

**Extras (after the core; none blocks the demo):**
* the RL flight / landing controller on MJX (Colab; RunPod only after showing the cost, cap ₹1000);
* brain + reflexes;
* RL walking gait v7 (v5/v6 never beat the scripted gentle25 crawl);
* VLA for the claw;
* `wind_hold` in Gazebo (worse claw landings offline);
* PX4 SITL;
* S1b hardware (motor / prop thrust stand, battery);
* the hip-pitch servo margin (1.35x) and the hip-yaw load risk.

## What needs Gazebo / GPU later (nothing today)

* **Gazebo (CPU):** S2-S6 physics (hover, gait, landings, grasp), S5 / S8 / S10 episodes.
* **GPU:** YOLO for camera tests (S6 / S9), Ollama for the agent (S7-S10), the VLM (later). Never two at once, and
  never at the same time as another project's GPU job.
* **Host only:** budget / description checks, mode + decision logic, the VLN validator, the guard rules, replaying
  logged episodes.

## Risks

| risk | effect | mitigation |
|---|---|---|
| the velocity controller does not like moving legs (inertia changes, contacts while armed) | wobble on takeoff / landing | legs fixed in `land` while airborne; enable the controller only after the stance check; PX4 SITL as plan B |
| landing bounce / tipping on the 4-foot diamond | falls | hold thrust at 80 % to 4-foot contact, soft leg gains, lower touchdown speed; measure in S3 / S5 |
| the crawl gait is slow or unstable with 1.3 kg on 12 small servos | walking is useless | 10 kg.cm servos; body shift; RL gait later; walking is mostly for short legs and carrying |
| servo torque at 56 % in the crawl stance with payload | servo overheating (hardware) | in sim: effort limits in the URDF; for hardware: bigger servos or a shorter femur |
| gripping in Gazebo (light objects, friction, prismatic fingers) | flaky grasps | reuse Gurdy 3.0's grasp lessons (friction, mass, inertia); confirmed-grip rule |
| downwash on the floor objects / claw | objects blown away | no hovering grasp in v1; land before grasping |
| flight time: 3.2 min with the S1 racing motors -> **6.5 min** with the F90 1300KV + 7-inch (efficiency pass) | missions run out of air time | walk by default; energy-priced decision; reserve rules; Li-ion option (about 15 min) if the mass target is relaxed |
| the 7-inch footprint (0.492 m) leaves 8 mm spare in 1.0 m doors under the flight-width rule | real doors narrower than 1.0 m are walk-only | the door-width check in the offline checks; walk through narrow doors |
| the energy price (133 s/Wh) is a design choice, not measured preference | walks legs the user would rather have flown | the user can say "fly"; tune the price on a dev set in S8 (never on held-out) |
| the trench is invisible to the 2D LiDAR | walking into the trench in a real deployment | map / ground truth now; down-camera hole detection later |
| the lab4 cap of 0.6 m (1.0 m walls) | "fly over" is mostly boxes, not walls; aerial search gain is small | `lab4_air` (2.5 m walls, cap 1.5 m) for flight tests; lab4 stays the Gurdy 3.0 baseline |
| RAM: Gazebo + agent + Ollama on 8 GB WSL | OOM | one heavy job at a time; headless Gazebo; small cameras |
| the plugin XML in `gurdy4.gazebo.xacro` is unverified | spawn errors in S2 | check against the installed gz-sim on day one of S2 |

## Prior work, and what is different here

* **Caltech M4 (Multi-Modal Mobility Morphobot).** Sihite, Kalantari, Nemovi, Ramezani, Gharib, *Nature
  Communications* 14, 2023 (doi 10.1038/s41467-023-39018-y). Appendages that are wheels, thrusters and legs: it flies,
  rolls, crawls, crouches, balances, tumbles, scouts and loco-manipulates.
* **Caltech LEONARDO (LEO).** Kim, Spieler, Lupu, Ramezani, Chung, "A bipedal walking robot that can fly, slackline,
  and skateboard", *Science Robotics* 6(59), Oct 2021. A biped whose leg joints and 4 shoulder thrusters are controlled
  together.
* **EPFL RAVEN.** Shin, Phan, Daley, Ijspeert, Floreano, "Fast ground-to-air transition with avian-inspired
  multifunctional legs", *Nature* 636, 2024. A fixed-wing drone with legs that walk, hop and jump to take off.
* *To confirm before citing (from memory, not re-checked today):*
  * Stanford SNAG, a perching quadrotor with bird-like graspers (Roderick, Cutkosky, Lentink, *Science Robotics*
    2021);
  * AerialVLN, vision-and-language navigation for UAVs (Liu et al., ICCV 2023);
  * TypeFly, LLM drone control (2023/24).

**What is different in Gurdy 4.0.** The cited robots are mostly about mechanisms and locomotion control. This project
is about the **autonomy stack on a walk + fly body**:

1. **Voice + LLM control** with grounded, validated plans (Gurdy 3.0's agent, guard and honest replies);
2. **fetch:** find an object by name, grasp it, carry it walking or flying, deliver it;
3. **choosing walk vs fly** per route leg, with explainable reasons (time, energy, gaps, people, payload, battery);
4. **VLN in 3D:** routes with per-step walk / fly, "fly over" and "land next to", altitude limits, aerial landmark
   search;
5. **safety testing:** rules enforced in both language and geometry, red-team suites, held-out tests committed before
   they run, with measured numbers only.

The hardware is a conventional quad with light legs: no transforming wheels and no thruster-assisted balance. That
is a deliberate simplification, and the contribution is in the software.

## Sources checked today

* M4: [Caltech library record](https://authors.library.caltech.edu/records/pch7d-bq204), [Caltech news](https://cast.caltech.edu/news/new-bioinspired-robot-flies-rolls-walks-and-more)
* LEONARDO: [Caltech ARCL page](https://aerospacerobotics.caltech.edu/leonardo), [Caltech news](https://mede.caltech.edu/news/leonardo-the-bipedal-robot-can-ride-a-skateboard-and-walk-a-slackline)
* RAVEN: [EPFL news](https://actu.epfl.ch/news/bird-inspired-drone-can-jump-for-take-off-4), [EPFL Infoscience](https://infoscience.epfl.ch/handle/20.500.14299/242310)
