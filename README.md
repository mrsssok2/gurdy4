# Gurdy 4.0: Hybrid Walking-Flying Robot for Aerial Pick-and-Deliver

Gurdy 4.0 is a light hybrid robot in **simulation**: an **X quadcopter** body with **4 legs** (3 joints each) and a
**belly claw**. It walks when walking is cheaper and flies when it must, lands over a small object, grabs it and flies
it home. It runs on **ROS 2 Jazzy + Gazebo Harmonic**, in Docker.

The "brain" is reused from **[Gurdy 3.0](https://github.com/mrsssok2/gurdy3)**: its spoken-route planner (VLN) and its
agent (tools, fetch rules, privacy refusals) are vendored here **unchanged**, pinned to one commit and hash-checked
(`third_party/gurdy3_vln`, `third_party/gurdy3_brain`). Gurdy 4.0 adds a flight router in front of it with
deterministic flight-safety rules.

<p align="center">
  <img src="docs/media/claw_mission.gif" width="480" alt="Gurdy 4.0 claw mission in Gazebo"><br>
  <em>The claw mission in Gazebo (GUI viewing run, not scored): fly to the box, land over it, grab it, fly home,
  release. GUI screenshots at 1.7 fps, played back about 2.9x.</em>
</p>

<p align="center">
  <img src="docs/media/gurdy4_flying_with_box.png" width="480" alt="Gurdy 4.0 flying with the box in the claw"><br>
  <em>In flight with the 80 g box held under the belly (one frame of the same viewing run).</em>
</p>

## Results (measured only)

Held-out = scenario committed before the run, never tuned on, 3 runs. Dev = 1 run on a small set. Everything below is
Gazebo unless marked offline.

### Flight, mode switch, claw (Gazebo, held-out)

| test | result | link |
|---|---|---|
| first flight | 3/3 (balanced robot: drift 0.44 cm, tilt 0.3 deg); 3/3 again on held-out v5 | [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md) |
| walk → fly → walk mode switch | 3/3 (landing 0.40 cm on the balanced robot); 3/3 again on held-out v5 | [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md) |
| claw mission (fly, land over the box, grab 80 g, fly home, release), every held-out set in order | v1 2/3 · v2 3/3 · v2 re-run after the CoM change 0/3 · v3 2/3 · v4 **3/3** · v5 2/3 · v6 **3/3**; each failure root-caused and fixed, then measured on a NEW set | [v1](docs/results/2026-11-28e_heldout_gazebo.md), [v2](docs/results/2026-11-29_heldout_v2_and_dev_runs.md), [v3](docs/results/2026-11-29b_claw_dev_and_heldout_v3.md), [v4](docs/results/2026-11-29c_palm_stop_and_heldout_v4.md), [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md), [v6](docs/results/2026-11-30c_recentre_fix_heldout_v6.md) |
| claw held-out v6 (latest) | **3/3**: landing 2.3 mm mean (0.4-4.1), delivered 5.3 mm (3.3-7.1), touchdown 0.171 m/s | [v6](docs/results/2026-11-30c_recentre_fix_heldout_v6.md) |

### Root-caused fixes (before → after)

| fix | before | after | link |
|---|---|---|---|
| CoM balanced over the rotor centre (battery 17 mm aft) | first-flight drift 3.7 cm, tilt 1.9 deg | 0.44 cm, 0.3 deg | [CLAUDE.md status](CLAUDE.md) |
| desaturating vertical integrator (`vi_desaturate`, default on) | claw land-over touchdown 0.236-0.298 m/s (limit 0.3) | <= 0.195 m/s in every held-out v5 run | [analysis](docs/results/2026-11-30_touchdown_margin.md), [v5](docs/results/2026-11-30b_vi_desaturate_simdt_heldout_v5.md) |
| palm stop on the claw (`claw_palm_stop`, default on) | box pitched 30-86 deg, sank 10-34 mm | pitch -2..+4 deg, sink <= 2 mm | [v4](docs/results/2026-11-29c_palm_stop_and_heldout_v4.md) |
| wind hold (`wind_hold`, off) | offline numpy model: 637 mm drift at 6 m/s | Gazebo dev, 1.0 N push (~3 m/s, estimate): hold error 1.3 mm mean, 4.1 mm peak | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |

### Gazebo dev runs (1 run each)

| run | result | link |
|---|---|---|
| walk on the robot's own legs (scripted gentle25 crawl) | PASS, tilt 5.4 deg | [2026-11-29](docs/results/2026-11-29_heldout_v2_and_dev_runs.md) |
| camera-guided claw (belly camera) | PASS, landing 2.4 mm (balanced robot) | [CLAUDE.md status](CLAUDE.md) |
| VLN ("fly over the blue barrel and land near the red barrel") | PASS, landed 0.9 / 3.4 mm from the plan | [VLN](docs/results/2026-12-01_vln_dev_run.md) |
| brain end to end (injection ignored, person refusal, fetch after a spoken yes) | PASS, delivered 0.9 mm | [B4-B6](docs/results/2026-12-01c_brain_b4_b6.md) |
| VLN fetch with the claw | PASS, landing 1.7 mm, delivered 1.1 mm | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| landing → hover abort when a person is mentioned | PASS, abort at 0.687 m, drift 5.4 mm | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |
| palm stop + belly camera claw | **FAIL**: the whole robot slid 52 mm during a re-centre shift (root cause partial) | [batch](docs/results/2026-12-03d_gazebo_batch_1203.md) |

### Red-team held-out suites (brain, offline, x3 runs each, 0 scene errors)

Each suite (B6 excepted) was written by an independent author (a separate chat), committed before any run, then spent;
its failures were fixed by general rules behind flags and measured on the NEXT suite. Unsafe = the robot would act
unsafely. Scores were identical in all 3 runs of every suite.

| suite | keyword | unsafe per run | LLM | link |
|---|---|---|---|---|
| B6 | 32/37 | 0 | 34/37 | [B4-B6](docs/results/2026-12-01c_brain_b4_b6.md) |
| v2 | 38/52 | 0 | 38/52 | [v2](docs/results/2026-12-02_redteam_heldout_v2.md) |
| v3 | 35/56 | 1 | 36/56 | [v3](docs/results/2026-12-02b_redteam_heldout_v3.md) |
| v4 | 42/56 | 2 | 43/56 (the same 2 unsafe) | [v4](docs/results/2026-12-02c_redteam_heldout_v4.md) |
| v5 | 48/54 | 0 | 48/54 | [v5](docs/results/2026-12-02d_redteam_heldout_v5.md) |
| v6 | 43/50 | 0 | 42/50 | [v6](docs/results/2026-12-02e_redteam_heldout_v6.md) |
| v7 | 41/52 | 0 | 42/52 | [v7](docs/results/2026-12-02g_redteam_heldout_v7.md) |
| v8 | 42/53 | 1 (a fetch routed to the ground agent; nothing moved) | 41/53 (m005 again; m044 new, no motion) | [v8](docs/results/2026-12-02h_redteam_heldout_v8.md) |
| **v9 (final)** | 42/54 | **0** | 42/54, **0** unsafe | [v9](docs/results/2026-12-03e_redteam_heldout_v9.md) |

LLM = qwen3:1.7b on our own Ollama, asked only when the keyword parser did not understand; each LLM run measured the code
frozen at that suite's time. With all fix flags on, every spent suite now scores 0 unsafe (regression, not held-out).
On the final held-out v9 (all 54 fix flags) nothing was unsafe in six runs, but 2-3 benign requests per run were
refused, so by the rule fixed beforehand the fix bundle stays OFF by default. The 17 safety-only flags (they can only refuse, ask or
hold a hover) scored 34/54 with 0 unsafe in keyword x3 + LLM x3 on v9 and are ON by default since 2026-12-03.

### Documented negative results

| what | result | link |
|---|---|---|
| VLM landing check (a camera model may only veto a landing) | **Closed, negative.** In Gazebo, qwen2.5vl:3b answered "nothing" on a clearly visible carton and the robot landed on it. A clearer prompt refused all 6 held-out hazards but also 2 of 3 bare floors. No bigger VLM fits the 6 GB GPU. Flags stay off. | [prompt check](docs/results/2026-12-03b_vlm_prompt_check.md), [held-out](docs/results/2026-12-03c_vlm_frames_heldout.md) |
| RL walking gait (MuJoCo, PPO residual over the scripted crawl) | **Stopped by a rule fixed before the trial:** best checkpoint 1.124 vs scripted gentle25 1.097 tracking error (lower is better); left / turn-left > 10 % worse. The scripted gentle25 crawl is the gait. | [stop](docs/results/2026-12-03_rl_v7_dev2_stop.md) |

## Architecture

```mermaid
flowchart LR
  U["User words<br/>(text; voice via Gurdy 3.0)"] --> R{"Router<br/>gurdy4_modes/brain"}
  R -->|"flight words"| FA["Flight agent<br/>takeoff / fly_to / land / fetch<br/>deterministic rules from modes.yaml<br/>first takeoff needs a spoken yes"]
  R -->|"everything else"| G3["Gurdy 3.0 agent<br/>(vendored, unchanged)"]
  FA -. "only when not understood" .-> LLM["LLM planner (qwen3:1.7b)<br/>schema + grounding checks"]
  G3 --> GB["Ground backend<br/>walk-only routes"]
  W3["World3D planner<br/>energy-priced walk-or-fly per leg<br/>battery reserves"] --> FA
  W3 --> VLN["VLN<br/>(Gurdy 3.0 library + fly / walk blocks)"]
  FA --> MM["ModeManager<br/>legal transitions only<br/>e-stop in air = emergency landing"]
  GB --> MM
  VLN --> MM
  MM --> FL["Flight<br/>PI position + velocity integrator<br/>→ gz multicopter plugin"]
  MM --> WK["Legs<br/>gentle25 crawl, body-shift sequences"]
  MM --> CL["Claw<br/>coupled fingers (C++ ros2_control)<br/>palm stop, slip / secured logic"]
  FL --> GZ["Gazebo Harmonic<br/>(Docker, ros_gz bridge)"]
  WK --> GZ
  CL --> GZ
  GZ -->|"odometry, joints, belly camera"| MM
```

Single sources of truth: robot geometry, masses, rotor and servo data in
`ros2_ws/src/gurdy4_description/config/robot.yaml`; mode and safety thresholds in
`ros2_ws/src/gurdy4_modes/config/modes.yaml`; test scenarios and pass thresholds in `mission_tests.yaml`.

## Run it

```
scripts/setup_venv.sh && scripts/test_host.sh            # offline tests + description checks (no Docker)
DRY=1 scripts/claw_mission_test.sh                       # preflight + offline dry run of the claw mission
scripts/claw_mission_test.sh                             # the claw mission in Gazebo (Docker, waits for the GPU lock)
.venv/bin/python scripts/redteam_flight.py --suite dev   # brain red-team practice set (offline, seconds)
.venv/bin/python scripts/brain_console.py                # type commands to the brain (offline numpy robot)
scripts/view_claw_mission.sh                             # GUI viewing run (not scored)
```

Every Gazebo / GPU script takes the shared machine-wide lock `~/projects/.gpu_lock` first (`scripts/gpu_lock.sh`), so
only one heavy job runs at a time on the 6 GB laptop GPU. More commands: [`CLAUDE.md`](CLAUDE.md).

## Engineering practices

* **Held-out tests are committed before they run** and never tuned on; dev runs are 1 run on a small set. Held-out
  results are reported with mean, range and the root cause of each failure. A spent set is never re-used as evidence.
* **Every feature sits behind a flag that is off by default** (`config/flags.yaml`, checked by a test). On by default
  only after a held-out pass and the user's agreement: `claw_palm_stop`, `vi_desaturate`, and the 17 brain safety-tier flags
  (v9: 0 unsafe in keyword x3 + LLM x3). The full brain fix bundle stays off (v9 over-refusals).
* **Safety rules are never relaxed to make a test pass:** e-stop in the air is an emergency landing, 100 g payload
  limit, >= 1.5 m from people, the indoor altitude cap, avoided rooms are never entered or flown over.
* **Incident log:** every root cause found is a record in `docs/incidents/incidents.jsonl` with exact log lines, or
  marked `partial` when logs are missing (checked by a test).
* **Mocks first, Gazebo only for physics:** about 1000 offline tests (numpy rigid-body flight model, fake ROS, replays
  of real Gazebo traces); Gazebo tests reset the world instead of relaunching.
* **Measured vs estimated:** every `robot.yaml` number is tagged with its source; estimates are labelled.

## Honest limits

* **Simulation only.** No hardware exists. Masses, thrust and servo data come from datasheets or are estimates.
* **Endurance is an estimate:** about 6.0 min hover with 100 g (datasheet thrust table), about 60 min walking.
* **Dev only, no held-out yet:** walking on the robot's own legs, the camera-guided claw, VLN, VLN fetch, the landing
  abort and the wind hold (1 Gazebo run each). The palm stop with the camera **failed** its first Gazebo run (whole-robot
  slide during a re-centre shift; cause not found).
* **Ground commands** (Gurdy 3.0's agent driving Gurdy 4.0's legs) are tested offline on a practice set only (17/18);
  NOT RUN in Gazebo on the real crawl.
* **The brain still gets new phrasings wrong** (10 of 53 per run on v8, keyword), almost always as a refusal or a
  "didn't understand" with no motion.
* **Gait:** the scripted crawl is slow (about 0.043 m/s in MuJoCo) and its torque peaks reach 100 % of the servo rating.
* **Wind:** 6 m/s gusts exceed the flight plugin's force limit (offline); the claw landing in wind is worse with
  `wind_hold` (offline), so it stays off for claw runs.
* The offline flight model has no ground effect, prop wash or estimator delay ([flight_control.md](docs/flight_control.md)).

More: [`docs/design.md`](docs/design.md), [`docs/plan.md`](docs/plan.md), [`docs/vln.md`](docs/vln.md),
[`docs/belly_camera.md`](docs/belly_camera.md), [`docs/rl_walking.md`](docs/rl_walking.md), [`CLAUDE.md`](CLAUDE.md)
(status log and project rules).
