# Gurdy 4.0: Hybrid Walking-Flying Robot for Aerial Pick-and-Deliver

Gurdy 4.0 is a light hybrid robot in simulation: an **X quadcopter** body with **4 legs** (3 joints each) and a
**belly claw**. It walks when walking is cheaper and flies when it must, for example over a trench, onto a shelf or
across clutter. It lands over a small object, grabs it, and flies it home. It runs on **ROS 2 Jazzy + Gazebo
Harmonic**.

The "brain" (spoken-route planning / VLN, safety rules, fetch, perception) is reused from
**[Gurdy 3.0](https://github.com/mrsssok2/gurdy3)**, a six-legged robot with an arm. Gurdy 3.0's VLN library is
vendored here unchanged, pinned to one commit and hash-checked (`third_party/gurdy3_vln`).

## In 30 seconds

* **What works in Gazebo (held-out, 3 runs each, scenarios committed before running):**
  * first flight **3/3**;
  * walk → fly → walk mode switching **3/3**;
  * the full claw mission (fly to a box, land over it, grab 80 g, fly home, release) **2/3**, then **3/3** on a
    second held-out set after one fix (re-centring over the box after the crouch).
* **How it decides:** an energy-priced walk-or-fly choice per route leg. Battery reserves, the indoor altitude cap and
  a 1.5 m clearance from people are hard rules that are never relaxed. When a route is unsafe it refuses and says why.
* **How it's built:**
  * every feature sits behind a flag that is off by default;
  * held-out tests are committed before they run and are never tuned on;
  * every root cause found goes into an incident log (`docs/incidents/incidents.jsonl`);
  * about 500 offline tests run in about 5 minutes without Docker.
* **Honest status:** simulation only. The VLN node and wind hold are tested offline only and are **NOT RUN in
  Gazebo**. The leg gait has one dev run in Gazebo and the camera-guided claw mission six (the last three passed; the last landed 13.7 mm off against a 20 mm limit). See the limits section.

<p align="center">
  <img src="docs/media/claw_mission.gif" width="480" alt="Gurdy 4.0 claw mission in Gazebo"><br>
  <em>The claw mission in Gazebo (GUI viewing run, not scored): fly to the box, land over it, grab it, fly home,
  release. GUI screenshots at 1.7 fps, played back about 2.9x.</em>
</p>

<p align="center">
  <img src="docs/media/gurdy4_flying_with_box.png" width="480" alt="Gurdy 4.0 flying with the box in the claw"><br>
  <em>In flight with the 80 g box held under the belly (one frame of the same viewing run).</em>
</p>

## Results

Every number below was measured. "Held-out" means the scenario was committed before any run and never tuned on.
"Dev" means a development run on the same scenarios used while building.

| result | type | what was measured | source |
|---|---|---|---|
| **first_flight 3/3** | held-out, Gazebo | altitude error max 3.3 mm (2.9-3.7), drift 3.6 cm, touchdown 0.151 m/s, tilt 1.9° | [`docs/results/2026-11-28e_heldout_gazebo.md`](docs/results/2026-11-28e_heldout_gazebo.md) |
| **mode_switch 3/3** | held-out, Gazebo | walk-fly-walk: landing offset 1.5 cm, touchdown 0.221 m/s; aborted flight: emergency descent touchdown 0.189 m/s | same |
| **claw_mission 2/3** | held-out, Gazebo | passes: landing over the box 1.7 cm (limit 2.0), delivered 2.7 cm, 57 s. Failure: the crouch drifted the body 27 mm, the box ended 34.5 mm off and was never grasped (root cause in the doc) | same |
| claw mission with re-centre after the crouch | dev, Gazebo, 1 run | PASS: re-centre 11.5 → 2.9 mm, delivered 1.8 cm. **Caveat:** it ran next to another project's simulation, so the evidence is contended | `CLAUDE.md` status, 2026-11-28 |
| **claw_mission held-out v2 3/3** (with the re-centre fix), re-run **3/3** on the later code | held-out, Gazebo | new box / home positions: landing over the box 7.6 mm mean (6.5-9.3), delivered 19.6 mm, touchdown 0.203 m/s, 61 s. Regression re-run: 5.8 mm (4.6-6.5), delivered 22.1 mm, touchdown max 0.222 m/s | [`docs/results/2026-11-29_heldout_v2_and_dev_runs.md`](docs/results/2026-11-29_heldout_v2_and_dev_runs.md) |
| re-runs after the CoM balance (battery 17 mm aft) | held-out + dev, Gazebo | first_flight 3/3 (drift 3.6 -> 0.44 cm); mode_switch held-out 3/3 (landing 1.5 -> 0.40 cm); vision dev PASS (13.7 -> 2.4 mm); **claw held-out v2 0/3** (landing 20.8 mm; box lost at liftoff; a knee stall): landing misses root-caused (integrator windup, INC-2026-11-29-06), the other two open | [`docs/results/2026-11-29_heldout_v2_and_dev_runs.md`](docs/results/2026-11-29_heldout_v2_and_dev_runs.md) |
| walking on its own legs (scripted gentle25 crawl) | dev, Gazebo, 1 run | PASS: goal error 46 mm, 0.068 m/s, walking tilt 5.4° max | same |
| camera-guided claw mission (belly camera) | dev, Gazebo, 6 runs | last 3 runs **PASS**; the last one: landing over the box 13.7 mm (limit 20), camera estimate 3.0 mm, delivered 2.7 cm, 59 s. Fixed on the way: no camera frames, a leg joint limit after the re-centre (INC-2026-11-29-03), camera/pose timing (INC-2026-11-29-04). Open: the landing swings 11-29 mm in the descent: root-caused (CoM 2.7 mm off the plugin's thrust centre, INC-2026-11-29-05), not fixed yet | same |
| hover in steady wind (numpy model, flag `wind_hold`) | dev, offline model | 6 m/s: 637 mm (drifting) → 3 mm; 4 m/s 47 → 3 mm; 2 m/s 28 → 3 mm. 6 m/s gusts NOT fixed (411 mm, force limit). The claw landing in wind gets worse with the flag (2 m/s: 19.8 mm, fail vs 4.5 mm, pass), so the flag stays off | [`docs/flight_control.md`](docs/flight_control.md) "Wind" |
| gait torque study (MuJoCo) | dev, MuJoCo | % of servo rating (hip yaw / hip pitch / knee), forward crawl: v1 64 / 34 / 60, gentle 52 / 22 / 46, gentle25 **46 / 19 / 41**, 0.043 m/s, 0 falls; peaks still reach 100 % | [`docs/gait_torque_study.md`](docs/gait_torque_study.md) |
| learned (RL) walking gait | dev, MuJoCo | **not usable yet:** residual PPO policies did not beat the scripted crawl (best 0.856 vs 0.797 eval error, lower is better) | [`docs/rl_walking.md`](docs/rl_walking.md), [`docs/results/2026-11-28g_rl_v6_dev1.md`](docs/results/2026-11-28g_rl_v6_dev1.md) |

Design estimates from datasheets and the budget (not measurements): 1476 g, thrust-to-weight 4.84 with a 100 g
payload, about 6.0 min of hover (`docs/parts.md`, `scripts/tw_sanity.py`).

## System architecture

```mermaid
flowchart LR
  subgraph Brain["Brain (reused from Gurdy 3.0)"]
    CMD["Text / voice command"] --> VLN["VLN planner<br/>third_party/gurdy3_vln (vendored, pinned)"]
  end
  VLN --> G4["Gurdy 4.0 VLN layer<br/>fly / walk / altitude / fly over / land near / fetch"]
  W3["World3D<br/>walk and fly paths on a grid"] --> DEC
  G4 --> DEC["Walk-or-fly decision<br/>energy price + safety rules"]
  DEC --> MIS["Mission steps<br/>WalkTo / Takeoff / FlyTo / Land / Claw"]
  MIS --> MM["Mode manager<br/>legal mode transitions, safety checks"]
  MM --> FL["Flight node<br/>velocity integrator"]
  MM --> LEG["Leg poses + crawl gait"]
  MM --> CLAW["Belly claw<br/>force limit, secured / slip"]
  FL --> GZ["Gazebo Harmonic<br/>multicopter velocity plugin"]
  LEG --> GZ
  CLAW --> GZ
  CAM["Belly camera + box detector<br/>(flag belly_camera)"] --> MM
  GZ --> CAM
```

## The claw mission

```mermaid
flowchart TD
  A["Stand, open claw"] --> B["Walk (if a leg is cheaper on foot)"]
  B --> C["Legs to the landing pose, then arm and take off"]
  C --> D["Fly to the box"]
  D --> E["Land over the box (body straddles it, max 4.4 cm tall)"]
  E --> F["Crouch (one leg at a time)"]
  F --> G["Re-centre: shift the body by IK with all feet planted"]
  G --> H["Close the claw: secured = stalled fingers + force"]
  H --> I["Legs to the landing pose, take off with 80 g"]
  I --> J["Fly home"]
  J --> K["Land"]
  K --> L["Release, stand"]
  H -. "object not seen / lost" .-> X["Fail safely: never fly an unconfirmed grip"]
  I -. "over 100 g or grip not confirmed" .-> X
```

## The walk-or-fly decision (per route leg)

```mermaid
flowchart TD
  S["Route leg from World3D:<br/>walk path, fly path, steps, gaps, people, ceiling"] --> HARD{"Hard rules"}
  HARD -->|"avoided room on the route"| R1["Refuse: never entered or flown over"]
  HARD --> WK{"Can walk?<br/>step <= 5 cm, gap >= 0.55 m,<br/>battery after the leg still covers walking home + 15 %"}
  HARD --> FY{"Can fly?<br/>flight enabled, altitude <= indoor cap,<br/>>= 1.5 m from people, clear landing spot,<br/>payload <= 100 g, battery >= 40 % to take off,<br/>>= 30 % after the flight, never stranded"}
  WK -->|no| NW["walk blocked"]
  FY -->|no| NF["fly blocked"]
  NW --> BOTH{"Both blocked?"}
  NF --> BOTH
  BOTH -->|yes| R2["Refuse with every reason<br/>e.g. battery 35 % is below the 40 % needed to take off"]
  WK -->|yes| COST
  FY -->|yes| COST["Cost = time + energy price (1 Wh ≈ 133 s of walking)<br/>+ a fly penalty; fly only if it saves >= 25 %"]
  COST --> OUT["walk or fly, with the reason"]
  P["Battery projected to the START of each leg<br/>and re-checked when the leg begins"] --> WK
  P --> FY
```

## Honest limits

* **Simulation only.** No hardware exists. Masses, thrust and servo data come from datasheets or are estimates (each
  value in `robot.yaml` is tagged with its source).
* **NOT RUN in Gazebo** (tested offline only):
  * VLN ROS node and its dev run;
  * wind hold;
  * the `lab4_air` and `lab4_air_fetch` worlds.
* **Claw held-out v2 fails 0/3 on the balanced robot** (3/3 before the CoM change): one landing 20.8 mm off (velocity
  integrator windup: anti-windup + a settled-hover landing added, NOT RUN in Gazebo yet), one box lost at liftoff and one
  knee stall (root causes not found). A new held-out set (v3) is committed and not run.
* **Dev runs only in Gazebo** (no held-out yet): walking on the robot's own legs (1 run, PASS) and the camera-guided
  claw mission (6 runs, the last three PASS; the last landed 13.7 mm off against a 20 mm limit). The descent swing
  (11-29 mm) is root-caused (the CoM sits 2.7 mm off the plugin's thrust centre), not fixed yet.
* **Learned walking is not usable yet;** the scripted crawl is better. Gait torque stays at 41-46 % of rating, and
  peaks reach 100 %.
* **Wind:** the claw landing over an object fails above 2 m/s; 6 m/s gusts exceed the flight plugin's force limit.
* **No LLM model has been run** on the Gurdy 4.0 VLN prompt. The tests use a fake LLM; the default is the keyword
  parser.
* The offline flight model has no ground effect, prop wash or estimator delay (`docs/flight_control.md`).

## Run it

```
scripts/setup_venv.sh && scripts/test_host.sh     # all offline tests + description checks (no Docker)
DRY=1 scripts/claw_mission_test.sh                # preflight + offline dry run of the claw mission
```

Gazebo tests run in Docker. Every Gazebo / GPU script takes a shared machine-wide lock first (`scripts/gpu_lock.sh`).

More: [`docs/design.md`](docs/design.md), [`docs/plan.md`](docs/plan.md), [`docs/vln.md`](docs/vln.md),
[`docs/belly_camera.md`](docs/belly_camera.md), [`CLAUDE.md`](CLAUDE.md) (status log and project rules).
