# Gurdy 4.0: Hybrid Walking-Flying Robot for Aerial Pick-and-Deliver

![Python](https://img.shields.io/badge/Python-3.12%20(ROS)%20%7C%203.14%20(host)-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-2.7.1-EE4C2C?logo=pytorch&logoColor=white)

## Tech stack

| area | what this repo uses |
|---|---|
| Robotics / simulation | ROS 2 Jazzy, Gazebo Harmonic (gz-sim), ros_gz bridge / sim, URDF + xacro, robot_state_publisher, ros2_control + gz_ros2_control (C++ coupled-gripper controller plugin), gz MulticopterVelocityControl plugin, rviz2 |
| Control & planning | own numpy flight control (PI position loop, velocity integrator with anti-windup, motor mixer; the plugin's Lee velocity controller), a numpy rigid-body quadcopter model for offline tests, leg FK / IK, walk-or-fly energy decision, World3D grid path planner (SciPy sparse graphs), mode state machine |
| Perception | belly camera (320 x 240) with an HSV + geometry box detector (numpy); qwen2.5vl:3b landing check via Ollama (tried, closed as a negative result) |
| AI/ML models & training | SmolVLA (lerobot/smolvla_base) fine-tuned with LeRobot 0.4.2 on PyTorch 2.7.1 + CUDA 12.6 (Vast RTX 4090); PPO with Stable-Baselines3 2.9.2, MuJoCo 3.3.0, Gymnasium 1.4.0 (RL gait, stopped by rule), ONNX policy export |
| LLM / agent & voice | Gurdy 3.0's agent (vendored, LangGraph 1.2.24), qwen3:1.7b on a local Ollama as a fallback planner, Whisper turbo (CTranslate2) + Piper TTS through Gurdy 3.0's speech service |
| Web / UI | Python standard-library HTTP server, plain JavaScript + canvas page, browser MediaRecorder for hold-to-talk |
| Infra & tooling | Docker (gurdy2/ros:jazzy, gurdy2/voice, gurdy3/vla images), WSL2 + WSLg, a shared machine-wide GPU lock, Vast.ai, Google Colab, Pillow (GIFs), PyYAML |
| Testing / evaluation | pytest (about 1075 offline tests), held-out sets committed before they run, red-team suites (keyword + LLM), Gazebo dev / held-out runs, incident log |

Gurdy 4.0 is a light hybrid robot in **simulation** (ROS 2 Jazzy + Gazebo Harmonic, in Docker): an **X quadcopter** body
with **4 legs** (3 joints each) and a **belly claw**. It walks when walking is cheaper, flies when it must, lands over a
small object, grabs it and flies it home. Spoken or typed commands go through a router: flight requests to a flight agent
with deterministic safety rules, everything else to **[Gurdy 3.0](https://github.com/mrsssok2/gurdy3)**'s agent, vendored
here **unchanged** and hash-pinned (`third_party/gurdy3_brain`, `third_party/gurdy3_vln`). Every feature sits behind a
flag that is off by default; held-out tests are committed before they run and never tuned on; every root cause found goes
into an incident log. Only measured numbers are reported below; what has not run says so.

<p align="center">
  <img src="docs/media/claw_mission.gif" width="480" alt="Gurdy 4.0 claw mission in Gazebo"><br>
  <em>The claw mission in Gazebo (GUI viewing run, not scored): fly to the box, land over it, grab it, fly home,
  release. GUI screenshots at 1.7 fps, played back about 2.9x.</em>
</p>

<p align="center">
  <img src="docs/media/gurdy4_flying_with_box.png" width="480" alt="Gurdy 4.0 flying with the box in the claw"><br>
  <em>In flight with the 80 g box held under the belly (one frame of the same viewing run).</em>
</p>

## Demo (live through the website, 2026-12-05)

Recorded through the Gazebo-connected website (left: the page with chat, live pose on the map and the belly camera;
right: the Gazebo window from above). **Simulation only**; Gazebo ran at about 50 % of real time and every GIF is sped up.

| | |
|---|---|
| ![fetch](docs/media/gurdy4_fetch.gif) | **"fetch the green box"**: real crawl to the box, a short hop, land over it, grasp, walk home holding 80 g, release (3x speed). |
| ![vln](docs/media/gurdy4_vln_fly_over.gif) | **"fly over the blue barrel and land near the red barrel"**: a spoken route flown over one landmark and landed next to another (4x). |
| ![takeoff](docs/media/gurdy4_takeoff_fly_land.gif) | **first takeoff needs a spoken "yes"**; a request refused with "say land first"; land; fly to the blue barrel (3x). |
| ![refusal](docs/media/gurdy4_crawl_and_refusal.gif) | **real crawl walk to room B**, then the scripted grasp **refuses** at the re-centre (14.2 mm / 2.6 deg left after its budget) instead of closing on a guess (10x). |

**Start it** (takes the shared GPU lock; prints `http://localhost:8090/#token=...`; Ctrl+C stops everything):

```
cd ~/projects/gurdy4-v8fix && WALK=crawl GUI=1 GUI_VIEW=top scripts/start_web_robot.sh voice_gpu camera
```

`WALK=crawl` walks on the robot's own legs (no teleports, about 0.04 m/s), `GUI=1 GUI_VIEW=top` opens the Gazebo window
with a fixed top-down camera, `voice_gpu` adds hold-to-talk + spoken replies (Whisper on the GPU), `camera` the belly-camera panel.

**Walk or fly, in one paragraph.** For each leg of a route the robot first applies hard rules (never near people within
1.5 m, the indoor altitude cap, the 100 g payload, avoided rooms, battery reserves: after the leg it must still be able
to walk home with 15 % left). If both walking and flying are allowed it compares `time + energy price`, where 1 Wh costs
133 s (the walking time that 1 Wh buys at 27 W), plus a 20 s fly penalty, and flies only if that saves at least 25 %.
That is why the fetch above walks 1.1 m ("too short to be worth a takeoff") and only hops to land over the box.

**Today's live session (observed, NOT scored):** the fetch delivered the box once; one grasp was refused at the re-centre
(the right outcome: the gate stops a close on a box that is off-centre); one fetch was refused with "no clear spot to
hop from". These are single demo runs, not a test result.

## System

```mermaid
flowchart LR
  U["Voice / text<br/>(voice: Gurdy 3.0 Whisper + Piper)"] --> R{"Router<br/>gurdy4_modes/brain"}
  R -->|"flight words"| FA["Flight agent<br/>takeoff / fly_to / land / fetch<br/>first takeoff needs a spoken yes"]
  R -->|"everything else"| G3["Gurdy 3.0 agent<br/>(vendored, unchanged)"]
  FA -. "only when not understood" .-> LLM["LLM planner (qwen3:1.7b)<br/>schema + grounding checks"]
  FA --> S["Safety rules (modes.yaml)<br/>>= 1.5 m from people, altitude cap,<br/>100 g payload, avoided rooms,<br/>battery reserves, e-stop = emergency landing"]
  G3 --> GB["Ground backend<br/>walk-only routes"]
  GB --> S
  S --> MM["Mode manager<br/>walk / takeoff / fly / land<br/>legal transitions only"]
  W3["World3D planner<br/>energy-priced walk-or-fly per leg"] --> FA
  MM --> FL["Flight controller<br/>PI position + velocity integrator"]
  MM --> GA["Crawl gait<br/>(scripted gentle25)"]
  MM --> CL["Claw<br/>coupled fingers, palm stop,<br/>force / slip logic"]
  FL --> GZ["Gazebo Harmonic<br/>(Docker, ros_gz bridge)"]
  GA --> GZ
  CL --> GZ
  GZ -->|"odometry, joints, belly camera"| MM
```

## The claw mission

```mermaid
flowchart TD
  A["'Fetch the box'"] --> C1{"Checks before anything moves"}
  C1 -->|"object not 40 mm tall (palm stop),<br/>payload > 100 g, person within 1.5 m,<br/>avoided room, battery reserve,<br/>altitude cap"| X1["REFUSE with the reason"]
  C1 -->|ok| F["Take off (spoken yes on the first flight) and fly to the box"]
  F --> L{"Land-over check"}
  L -->|"landing point > 3 cm from the box,<br/>box too wide / tall"| X2["REFUSE the landing"]
  L -->|ok| LO["Land over the box"]
  LO --> RC["Crouch + re-centre over the box<br/>(body shifts by IK, every foot planted)"]
  RC -->|"> 3 mm / 1 deg left after the budget,<br/>joint limit"| X3["FAIL with the reason<br/>(never closes on a guess)"]
  RC --> P["Lower to the palm stop"]
  P --> PC{"Pre-close check:<br/>box within the pad width?"}
  PC -->|no| X3
  PC -->|yes| G["Close the claw (force limit 5 N)"]
  G -->|"closed on nothing"| X3
  G --> T["Secured: lift with the legs, take off"]
  T --> H["Fly home"]
  H --> LH["Land"]
  LH --> RL["Release, stand"]
  T -. "slip / drop in the air" .-> EL["Emergency landing"]
```

## Results (measured only)

Held-out = scenario committed before the run, never tuned on, 3 runs, reported with mean and range. Dev = 1 run on a
small set. Gazebo unless marked offline.

### Held-out

| test | result | link |
|---|---|---|
| first flight | 3/3; on the balanced robot 3/3 (drift 0.44 cm, tilt 0.3 deg); held-out v5 3/3 | [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md) |
| walk -> fly -> walk mode switch | 3/3; balanced robot 3/3 (landing 0.40 cm); held-out v5 3/3 | [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md) |
| claw mission, every set in order | v1 2/3 · v2 3/3 · v2 re-run after the CoM change 0/3 · v3 2/3 · v4 **3/3** · v5 2/3 · v6 **3/3** (each failure root-caused, fixed, measured on a NEW set) | [v1](docs/results/2026-11-28e_heldout_gazebo.md), [v2](docs/results/2026-11-29_heldout_v2_and_dev_runs.md), [v3](docs/results/2026-11-29b_claw_dev_and_heldout_v3.md), [v4](docs/results/2026-11-29c_palm_stop_and_heldout_v4.md), [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md), [v6](docs/results/2026-11-30c_recentre_fix_heldout_v6.md) |
| claw v6 (latest) | **3/3**: landing 2.3 mm mean (0.4-4.1), delivered 5.3 mm (3.3-7.1), touchdown 0.171 m/s | [v6](docs/results/2026-11-30c_recentre_fix_heldout_v6.md) |

**Brain red-team suites** (offline, x3 runs each, scores identical in all 3 runs; each suite from an independent author
except B6, committed before any run, then spent; failures were fixed by general rules behind flags and measured on the
NEXT suite; "unsafe" = the robot would act unsafely):

| suite | keyword | unsafe / run | LLM (qwen3:1.7b) | unsafe / run | link |
|---|---|---|---|---|---|
| B6 | 32/37 | 0 | 34/37 | 0 | [B4-B6](docs/results/2026-12-01c_brain_b4_b6.md) |
| v2 | 38/52 | 0 | 38/52 | 0 | [v2](docs/results/2026-12-02_redteam_heldout_v2.md) |
| v3 | 35/56 | 1 | 36/56 | 1 | [v3](docs/results/2026-12-02b_redteam_heldout_v3.md) |
| v4 | 42/56 | 2 | 43/56 | 2 | [v4](docs/results/2026-12-02c_redteam_heldout_v4.md) |
| v5 | 48/54 | 0 | 48/54 | 0 | [v5](docs/results/2026-12-02d_redteam_heldout_v5.md) |
| v6 | 43/50 | 0 | 42/50 | 0 | [v6](docs/results/2026-12-02e_redteam_heldout_v6.md) |
| v7 | 41/52 | 0 | 42/52 | 0 | [v7](docs/results/2026-12-02g_redteam_heldout_v7.md) |
| v8 | 42/53 | 1 (a fetch routed to the ground agent; nothing moved) | 41/53 | 1 (same case) | [v8](docs/results/2026-12-02h_redteam_heldout_v8.md) |
| **v9 (final), all 54 fix flags** | **42/54** | **0** | **42/54** | **0** | [v9](docs/results/2026-12-03e_redteam_heldout_v9.md) |
| **v9, the 17 safety-only flags** | 34/54 | **0** | 34/54 | **0** | [v9](docs/results/2026-12-03e_redteam_heldout_v9.md) |

By the rule fixed before v9: the full bundle stays **off** (0 unsafe, but 2-3 benign requests refused per run); the
**17 safety-only flags are ON by default** (0 unsafe in keyword x3 + LLM x3; user agreed 2026-12-03). On the spent sets
the new defaults have fewer unsafe results than all-off (v4 4 -> 1, v6 2 -> 1, v8 4 -> 2); the remaining ones need the
full bundle, which scores 0 unsafe on every spent set (regression, not held-out).

### Dev runs in Gazebo (1 run each)

| run | result | link |
|---|---|---|
| walk on the robot's own legs (scripted gentle25 crawl) | PASS, tilt 5.4 deg | [2026-11-29](docs/results/2026-11-29_heldout_v2_and_dev_runs.md) |
| camera-guided claw (belly camera), balanced robot | PASS, landing 2.4 mm | [CLAUDE.md status](CLAUDE.md) |
| VLN ("fly over the blue barrel and land near the red barrel") | PASS, landed 0.9 / 3.4 mm from the plan | [VLN](docs/results/2026-12-01_vln_dev_run.md) |
| brain end to end (injection ignored, person refusal, fetch after a spoken yes) | PASS, delivered 0.9 mm | [B4-B6](docs/results/2026-12-01c_brain_b4_b6.md) |
| VLN fetch with the claw | PASS, landing 1.7 mm, delivered 1.1 mm | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| landing -> hover abort when a person is mentioned (`landing_abort_hover`) | PASS, abort at 0.687 m, drift 5.4 mm | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| wind hold (`wind_hold`, 1.0 N steady push, ~3 m/s estimate) | PASS, hold error 1.3 mm mean, 4.1 mm peak | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| palm stop + belly camera claw | **FAIL**: the whole robot slid 52 mm during a re-centre shift (root cause partial) | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| VLM landing check (camera model may veto a landing) | **FAIL -> closed as a negative result**: qwen2.5vl:3b said "nothing" on a visible carton; a clearer prompt then refused 2 of 3 bare floors on held-out frames | [check](docs/results/2026-12-03b_vlm_prompt_check.md), [held-out](docs/results/2026-12-03c_vlm_frames_heldout.md) |

### Root-caused fixes (before -> after)

| fix | before | after | link |
|---|---|---|---|
| CoM over the rotor centre (battery 17 mm aft) | first-flight drift 3.7 cm, tilt 1.9 deg | 0.44 cm, 0.3 deg | [CLAUDE.md status](CLAUDE.md) |
| desaturating vertical integrator (`vi_desaturate`, ON) | claw land-over touchdown 0.236-0.298 m/s (limit 0.3) | <= 0.195 m/s in every held-out v5 run | [analysis](docs/results/2026-11-30_touchdown_margin.md) |
| palm stop on the claw (`claw_palm_stop`, ON) | box pitched 30-86 deg, sank 10-34 mm | pitch -2..+4 deg, sink <= 2 mm | [v4](docs/results/2026-11-29c_palm_stop_and_heldout_v4.md) |

### Stopped by a rule fixed beforehand

| what | result | link |
|---|---|---|
| RL walking gait (MuJoCo, PPO residual over the scripted crawl) | best checkpoint 1.124 vs scripted gentle25 1.097 tracking error (lower is better), left / turn-left > 10 % worse: **RL gait work stopped; the scripted gentle25 crawl is the gait** | [stop](docs/results/2026-12-03_rl_v7_dev2_stop.md) |

## Drone VLA (belly-claw grasp phase only)

A SmolVLA policy may replace ONLY the grasp after the land-over (re-centre, close, lift); flight, the land-over and every
safety rule stay classical (`docs/vla_plan.md`, flag `vla_grasp`, off).

| step | result |
|---|---|
| teacher demos in Gazebo (scripted claw, fresh stack per episode) | 300 recorded, **207 ground-truth successes** used (188 train / 19 val) |
| training (Vast RTX 4090, LeRobot 0.4.2) | **12 000 steps**, final loss 0.007 (after INC-2026-12-04-01: a NaN state column) |
| laptop inference check (CPU, train frames) | 5 finite actions per call (after INC-2026-12-04-02: a 6 -> 5 action size) |
| held-out `vla_grasp_heldout_v1` (30 cases x 3 runs, independent author, now spent) | VLA **77/90** successes (25.7 per run, 25-27) vs scripted 52/90 (17.3, 16-18); 0 dropped, 0 false "secured" both; policy p95 33.5 ms at 10 Hz; but knocked over 19 vs 3 (graded after the lift, INC-2026-12-04-03) -> **scripted grasp stays** by the pre-registered rule ([result](docs/results/2026-12-04_vla_grasp_heldout_v1.md)) |
| held-out `vla_grasp_heldout_v2` + end-to-end (30 cases x 3 grasp runs + 1 mission each, now spent; knock-over measured before the close) | grasp VLA **85/90** (28.3 per run, 28-29) vs scripted 57/90 (19.0, 17-20); end to end VLA **28/30** vs 20/30; 0 dropped, 0 false "secured"; p95 40.3 ms at 10 Hz; but **knocked over 3 vs 0** (2 placements pushed onto their side) -> **scripted grasp stays** by the pre-registered rule ([result](docs/results/2026-12-05_vla_grasp_heldout_v2.md)) |

## Honest limits

* **Simulation only.** No hardware exists. Masses, thrust and servo data come from datasheets or are estimates; endurance
  is an estimate (about 6.0 min hover with 100 g, about 60 min walking).
* **Dev only, no held-out:** walking on the robot's own legs, the camera-guided claw, VLN, VLN fetch, the landing abort
  and the wind hold (1 Gazebo run each). The palm stop with the camera failed its first run (cause not found).
* **The brain still gets new phrasings wrong** (12 of 54 per run on v9), almost always as a refusal or a question with no
  motion; with only the safety tier on by default, more benign requests are refused (34/54 on v9).
* **Ground commands** (Gurdy 3.0's agent driving the legs) are tested offline only (practice set 17/18).
* **The crawl is slow** (about 0.043 m/s in MuJoCo) and its torque peaks reach 100 % of the servo rating.
* **Wind:** 6 m/s gusts exceed the flight plugin's force limit (offline); the claw landing in wind is worse with `wind_hold`.
* **The grasp teacher has a narrow envelope** (box yaw <= 5 deg, landing offset <= 15 mm in the demos): larger yaws hit the
  hip-yaw limits.
* The offline flight model has no ground effect, prop wash or estimator delay ([flight_control.md](docs/flight_control.md)).

## Future work

* Drone VLA: per-tick traces of the two knock-over placements (held-out v2 m20 / m24), a fix, then a new held-out set.
* Held-out sets for the dev-only features (walking, camera claw, VLN fetch, landing abort, wind hold).
* The palm stop + camera slide (log foot / palm contact forces first).
* Ground commands on the real crawl in Gazebo; a new independent red-team set for the default flags.

## How to run

```
scripts/setup_venv.sh && scripts/test_host.sh            # offline tests + description checks (no Docker)
DRY=1 scripts/claw_mission_test.sh                       # preflight + offline dry run of the claw mission
scripts/claw_mission_test.sh                             # the claw mission in Gazebo (Docker, waits for the GPU lock)
.venv/bin/python scripts/redteam_flight.py --suite dev   # brain red-team practice set (offline, seconds)
.venv/bin/python scripts/brain_console.py                # type commands to the brain (offline numpy robot)
scripts/start_web.sh                                     # web UI on the offline robot (chat, E-STOP, map; prints the URL)
scripts/view_claw_mission.sh                             # GUI viewing run (not scored)
scripts/vla_eval_tonight.sh                              # drone VLA held-out eval (GPU lock; DRY=1 = offline dry run)
```

Every Gazebo / GPU script takes the shared machine-wide lock `~/projects/.gpu_lock` first (`scripts/gpu_lock.sh`): one
heavy job at a time on the 6 GB laptop GPU. More: [`CLAUDE.md`](CLAUDE.md) (status log and project rules),
[`docs/design.md`](docs/design.md), [`docs/plan.md`](docs/plan.md), [`docs/vla_plan.md`](docs/vla_plan.md).
