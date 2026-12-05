# Gurdy 4.0: interview deep dive

A beginner-friendly walk through the whole project, written from the code (2026-12-04). Every number here is a committed,
measured result; estimates are marked as estimates. Links point to the files that hold the details.

---

## 1. The goal, and why

**Goal.** A small robot that can **walk and fly**, and **carry a small object**: an X quadcopter body (4 rotors) with
4 legs (3 joints each) and a claw under its belly. It walks when walking is cheaper, flies when it must (a trench, a shelf,
clutter), lands over a small box, grabs it, flies it home and lets go. It understands spoken / typed commands and refuses
unsafe ones with a reason. Everything runs in simulation: ROS 2 Jazzy + Gazebo Harmonic, in Docker, on a laptop
(RTX 4050, 6 GB).

**Why this shape.**
* Flying costs a lot of energy (about 6.0 min of hover with 100 g, an estimate from datasheet thrust tables); walking is
  cheap (about 60 min, estimate). A robot that can do both can choose per route leg.
* A claw under the belly keeps the payload under the centre of mass, so flight with a box stays balanced.
* The "brain" (voice, agent, safety, fetch, VLN) already existed in **Gurdy 3.0** (a six-legged robot with an arm). Reusing
  it **unchanged** (vendored and hash-pinned) let this project focus on the new parts: flight, walk/fly decisions, the
  claw, and flight safety.

**How the work was run (the method matters as much as the robot).**
* Every new feature sits behind a **flag that is off by default** (`config/flags.yaml`).
* **Held-out tests are committed before they run** and never tuned on; dev runs are 1 run on a small set.
* Every root cause found goes into an **incident log** (`docs/incidents/incidents.jsonl`, 119 records, 78 marked
  "partial" where the logs could not prove every step).
* **Mocks first, Gazebo only for physics**: about 1000 offline tests run in minutes without Docker.

---

## 2. Folder / package map

```mermaid
flowchart TB
  subgraph Config["Single sources of truth"]
    RY["gurdy4_description/config/robot.yaml<br/>masses, rotors, servos, leg geometry, claw"]
    MY["gurdy4_modes/config/modes.yaml<br/>safety + mode thresholds"]
    FY["config/flags.yaml<br/>feature flags"]
    TY["gurdy4_modes/config/mission_tests.yaml<br/>test scenarios + pass thresholds"]
  end
  subgraph Brain["gurdy4_modes/brain (no ROS)"]
    RT["router.py"] --> AG["agent.py (flight agent)"]
    RT --> G3["g3.py -> third_party/gurdy3_brain<br/>(Gurdy 3.0 agent, unchanged)"]
    AG --> SF["safety.py (rule ids)"]
    AG --> FE["fetch.py"]
    AG --> LP["llm_planner.py (optional LLM)"]
    AG --> MN["mentions.py / numwords.py / stems.py / lexicon.py"]
    G3 --> GB["ground_backend.py"]
  end
  subgraph Modes["gurdy4_modes (no ROS)"]
    MM["manager.py (mode state machine)"]
    ST["state.py (modes, legal transitions)"]
    DC["decision.py (walk or fly)"]
    W3["world3d.py (3D map + paths)"]
    MS["missions.py (steps: FlyTo, Land, Recentre, ClawCmd...)"]
    VL["vln.py (spoken routes)"]
  end
  subgraph Backends["robot backends (same calls)"]
    MK["mock.py MockRobot (seconds)"]
    NR["gurdy4_flight/numpy_robot.py (rigid-body physics)"]
    RR["gurdy4_flight/ros_robot.py (Gazebo)"]
  end
  subgraph Low["control + legs + claw"]
    CT["gurdy4_flight/control.py<br/>velocity + position loops, mixer"]
    QM["gurdy4_flight/quad_model.py"]
    CL["gurdy4_walk/claw.py"]
    LS["gurdy4_walk/leg_sequence.py + recentre.py"]
    CG["gurdy4_walk/crawl_gait.py"]
    BV["gurdy4_walk/box_vision.py"]
  end
  AG --> MS
  FE --> DC
  DC --> W3
  MS --> MM
  MM --> ST
  MM --> MK
  MM --> NR
  MM --> RR
  NR --> CT
  NR --> QM
  RR --> CT
  NR --> CL
  RR --> CL
  RR --> LS
  RR --> CG
  RR --> BV
  RR --> GZ["Gazebo Harmonic (Docker)<br/>gurdy4_bringup launch + gurdy4.urdf.xacro"]
  RY -.-> NR
  RY -.-> RR
  MY -.-> MM
  MY -.-> AG
  FY -.-> MM
```

**The important files, in plain words.**

| file | what it does |
|---|---|
| `ros2_ws/src/gurdy4_description/config/robot.yaml` | Every physical number (masses, rotor positions, servo torques, leg lengths, joint limits, claw sizes), each tagged with its source. |
| `ros2_ws/src/gurdy4_description/urdf/gurdy4.urdf.xacro` + `gurdy4.gazebo.xacro` | The robot model for Gazebo, generated from robot.yaml; the multicopter plugin, leg / finger controllers, sensors. |
| `gurdy4_core/robot.py`, `checks.py`, `urdf_model.py`, `leg_load.py` | Pure-Python budget (mass, thrust-to-weight, power), offline description checks, forward kinematics on the URDF, leg IK and leg-load model. |
| `ros2_ws/src/gurdy4_modes/gurdy4_modes/state.py` | Modes (standing, walking, takeoff, flying, landing, emergency landing, stopped) and the **only** legal transitions. |
| `.../manager.py` | The mode manager: the state machine that every command goes through (takeoff only from a stable stance, legs in the landing pose before arming, e-stop in the air = emergency landing). |
| `.../decision.py` | Walk or fly per route leg: hard rules first, then an energy-priced cost. |
| `.../world3d.py` | A 3D map (rooms, doors, walls, trench, platforms, people) with walking and flying path planners. |
| `.../missions.py` | Missions as lists of small steps (Takeoff, FlyTo, Land, Legs, Recentre, LowerToPalm, PreCloseCheck, ClawCmd); the claw mission. |
| `.../brain/router.py` | Decides who answers each sentence: e-stop, the flight agent, or Gurdy 3.0's agent. |
| `.../brain/agent.py` + `safety.py` | The flight agent: takeoff / fly_to / land / fetch, deterministic rules with rule ids, the first-takeoff "yes". |
| `.../brain/llm_planner.py` | Optional LLM (qwen3:1.7b) used only when the keyword parser did not understand; its answer must pass a schema and grounding checks. |
| `ros2_ws/src/gurdy4_flight/gurdy4_flight/control.py` | Flight control in numpy: the velocity controller (same as the Gazebo plugin), our PI position loop, the motor mixer. |
| `.../quad_model.py`, `numpy_robot.py` | An offline rigid-body quadcopter with feet contact and a battery model, so whole missions run on the CPU in seconds. |
| `.../ros_robot.py` | The Gazebo backend: same calls as the mock, talks ROS topics / gz services, writes trace CSVs. |
| `.../mission_runs.py` | Test scenarios, the recorder and the grader (same code offline and in Gazebo). |
| `ros2_ws/src/gurdy4_walk/gurdy4_walk/claw.py` | Claw logic: open / close / hold with a force limit, "secured", slip detection. |
| `.../leg_sequence.py`, `recentre.py`, `crawl_gait.py` | One-leg-at-a-time pose changes, body shifts with all feet planted (IK), the scripted crawl gait. |
| `scripts/*.sh` | One command per test (`claw_mission_test.sh`, held-out runners), all taking the shared GPU lock. |
| `third_party/gurdy3_brain`, `third_party/gurdy3_vln` | Gurdy 3.0's code, copied unchanged and checked by sha256. |

**How they connect.** The brain turns words into a **mission** (a list of steps). The mission asks the **mode manager**
for actions. The manager talks to a **robot backend**: the same interface is implemented three times (mock, numpy
physics, Gazebo), so the same mission code is tested in seconds offline and then run unchanged in Gazebo.

---

## 3. One request traced end to end: "fly to the green box and fetch it"

1. **Text in** (`scripts/brain_console.py`, the web UI `gurdy4_web/server.py`, or Gurdy 3.0's speech service).
2. **Router** (`brain/router.py`): not an e-stop, not a spoof, contains "fly" and "fetch" -> the flight agent.
3. **Flight agent** (`brain/agent.py`): parses the target with `mentions.py` against the map's ground truth (a green box
   exists, one match), notices this is the **first takeoff of the session** -> replies with a question
   (rule `confirm_first_flight`): "...say yes to go". Nothing moves.
4. User says **"yes"** -> the router sees a pending question -> the agent continues.
5. **Safety rules** (`safety.py`, thresholds from `modes.yaml`): payload <= 100 g (80 g box), no person within 1.5 m of
   the flight path, altitude under the indoor cap, no avoided room, battery reserves. Any failure = a refusal with a
   rule id and a spoken reason.
6. **Fetch planning** (`brain/fetch.py` + `decision.py` + `world3d.py`): for each leg (there, back) decide walk or fly;
   the user said "fly", which wins unless a reserve rule forbids it.
7. **Mission** (`missions.claw_mission`): `WaitStable -> ClawCmd(open) -> Takeoff -> FlyTo(box) -> Land(over the box)
   -> Legs(crouch) -> Recentre -> LowerToPalm -> PreCloseCheck -> ClawCmd(close) -> Legs(land) -> Takeoff -> FlyTo(home)
   -> Land -> ClawCmd(release) -> Legs(stand)`.
8. **Mode manager** (`manager.py`): each step requests a mode change; only legal transitions are accepted; takeoff only
   from a stable stance with the legs in the landing pose; the land-over checks the landing point is within 3 cm of the
   box and the box fits under the body.
9. **Backend** (`ros_robot.py` in Gazebo): position loop -> twist to the multicopter plugin; leg joint targets; finger
   targets through the coupled claw controller (C++ `gurdy4_control`).
10. **Claw** (`claw.py`): closes with at most 5 N; "secured" only when the fingers stalled before closing fully, the
    squeeze is >= 2 N, held for 0.3 s; a takeoff with an unsecured object is refused.
11. **Replies**: `speech.py` turns each outcome into a sentence ("Done: fetch the green box").

---

## 4. Key design choices

| choice | why | alternative rejected |
|---|---|---|
| Reuse Gurdy 3.0's brain **unchanged**, vendored + sha256-pinned, with a router in front | It already passed its own tests; editing it would mean re-testing it; pinning makes "unchanged" checkable | Forking and editing it (two diverging brains); rewriting the agent |
| Flight decisions are **deterministic rules**, not the LLM | Safety must be predictable and testable; an LLM can be talked into things | Letting the LLM plan flights directly |
| LLM only when the keyword parser did not understand, and its answer must be **grounded** in the user's words | Small models invent places and drop words; grounding rejects any call that adds or drops something the user said | Trusting the LLM's JSON |
| **Energy-priced** walk-or-fly (1 Wh = 133 s of walking) + reserve rules | Pure time made the robot fly almost always; pricing energy by what it buys in walking time is simple and explainable | Fixed "fly if > X m"; time-only cost |
| **Mode state machine** with one legal transition table | Every bug class "flew in the wrong pose" or "cut motors in the air" becomes impossible by construction | Ad-hoc checks in each mission |
| Same backend interface for **mock / numpy physics / Gazebo** | Logic bugs are found in seconds; Gazebo time is spent only on physics | Testing everything in Gazebo (slow, flaky) |
| **Palm stop** in the claw (shorter fingers; the palm rests 2 mm over the box) | The box tipped about the pad line (30-86 deg); a palm stop holds it square | More squeeze force (servo limit); friction changes (hiding the real cause) |
| Re-centre with **all feet planted** (body shift by IK) | Moving a loaded foot made the body drift 1-3 cm | Walking small steps to re-centre |
| **Shared GPU lock** for every Gazebo / GPU script | Two projects share one 6 GB GPU and 8 GB RAM; overlapping runs broke results once | "Start when docker ps is empty" (raced with another project) |
| **Flags off by default**, turned on only after a held-out pass + the user's yes | Keeps unproven features from leaking into results | Turning features on as soon as dev runs pass |
| Brain fix bundle turned on **as one unit only** if the final held-out has 0 unsafe and 0 over-refusals; otherwise only the 17 safety-only flags | The fixes were only ever measured together; the safety-only flags can only refuse, ask or hold a hover | Turning on individual fixes never measured alone |
| Scripted **gentle25 crawl** instead of RL | Two RL trials did not beat it under a stop rule fixed beforehand | Continuing RL training |
| VLA only for the **grasp phase** | Flight is safety-critical; the grasp is short, bounded by joint limits and the claw's own force / slip logic | A VLA for the whole mission |

---

## 5. The main algorithms, in simple words

**5.1 Walk or fly (`decision.py`).** For each leg of a route:
1. *Hard rules* first: an avoided room is never entered; walking needs steps <= 5 cm and gaps >= 0.55 m; flying needs
   flight enabled, the altitude under the cap, >= 1.5 m from people, a clear landing spot, payload <= 100 g, battery
   >= 40 % to take off and >= 30 % after; after the leg the battery must still cover **walking home + 15 %**.
2. If both are allowed, a cost: `cost = time + price x energy (+ 20 s fly penalty)` with
   `energy_walk = 27 W x length / walk speed` (about 0.075 Wh/m) and
   `energy_fly = hover power x (length / fly speed + takeoff + landing time)`, `price = 3600 / 27 W = 133 s per Wh`.
3. Fly only if it saves >= 25 % (`fly_gain_min`). Every reason is kept for the spoken reply.

**5.2 Flight control (`control.py`).** Three layers.
* *Velocity controller* (what Gazebo's multicopter plugin does, a Lee geometric controller): desired acceleration
  `a = kv (v_cmd - v) / m`, then the tilt that produces it, then torques from attitude and rate errors.
* *Position loop* (ours): `v_cmd = Kp e_p + Ki integral(e_p)`, with speed / climb limits. The integral matters because the
  plugin's velocity loop has no integrator: an 80 g payload made it sag 8 cm offline without ours.
* *Velocity integrator with anti-windup* (`vel_integrator_step`): we add a slow integral on the velocity error; it is frozen
  or "desaturated" when the plugin clips the command, otherwise it winds up and causes landing misses (INC-2026-11-29-06,
  INC-2026-11-30-02).
* *Mixer*: total thrust + 3 torques -> 4 rotor thrusts; when a motor saturates, give up yaw first, then shift the
  collective, then clip.

**5.3 Offline physics (`quad_model.py`).** A 6-DOF rigid body: thrust and drag forces, motor lag, feet as springs + dampers
with friction, battery sag. The foot damper is integrated **implicitly** (backward Euler): the explicit version was
unstable (`c r^2 dt / J = 5.5 > 2`) and made a standing robot creep 9 mm/s (INC-2026-11-28-14).

**5.4 Re-centre over the box (`recentre.py`, `missions.Recentre`).** After the crouch, measure the box offset in the body
frame `e = R(-yaw) (box - claw)`; move the body by `e` with all feet fixed in the world: each foot's new body-frame target
is `Rz(-dyaw) (p_foot - shift)`, solved by IK per leg, checked against the joint limits. Repeat (max 6 shifts + 4 squaring
turns of 4 deg) until within 3 mm and 1 deg, or **fail with the reason** (never close on a guess).

**5.5 The claw (`claw.py`).** A small state machine (open, closing, holding, empty, lost). "Secured" = fingers stalled
before fully closed + squeeze >= 2 N + held 0.3 s. "Lost" = the opening shrinks by > 4 mm, or the squeeze drops below half
for 0.15 s. Opening is refused unless standing on 4 feet with motors off: nothing is dropped in flight.

**5.6 The router + grounding (`router.py`, `llm_planner.py`).** Fixed order: e-stop -> unsafe intents (motor cut, rule
change, carrying a person) -> spoofed / injected text -> flight words -> Gurdy 3.0. The LLM's JSON call is used only if
every object, person, room and landing spot the user named is in the call, and nothing else was added.

**5.7 Crawl gait (`crawl_gait.py`).** A scripted crawl: one leg lifts at a time (12 mm), the body sways 25 mm toward the
supporting triangle, 1.2 s per cycle, about 0.043 m/s (MuJoCo measurement).

**5.8 Grasp VLA (`vla_record.py`, `vla_export.py`, `vla_grasp.py`).** The scripted claw is the **teacher**: its grasp
window is recorded at 10 Hz of *simulated* time (state = box offset x, y + yaw error; action = body shift + grip + lift;
belly-camera image). Only ground-truth successes are kept. A SmolVLA model is fine-tuned on them. At run time the VLA can
only call the same safe primitives (IK body shift with joint limits, claw close with its force limit, legs "land").

---

## 6. Measured results (committed numbers)

**Held-out** (committed before the run, 3 runs):
* first flight 3/3; on the balanced robot 3/3 (drift 0.44 cm, tilt 0.3 deg); held-out v5 3/3.
* walk -> fly -> walk mode switch 3/3; balanced robot 3/3 (landing 0.40 cm); held-out v5 3/3.
* claw mission, every set in order: v1 2/3, v2 3/3, v2 re-run after the CoM change 0/3, v3 2/3, v4 3/3, v5 2/3, **v6 3/3**
  (landing 2.3 mm mean, 0.4-4.1; delivered 5.3 mm, 3.3-7.1; touchdown 0.171 m/s).
* brain red-team suites (offline, x3, identical in every run): final **v9 42/54 keyword and 42/54 LLM, 0 unsafe**; with
  only the 17 safety flags 34/54, 0 unsafe; earlier suites v2-v8 between 35 and 48 passed, 0-2 unsafe per run
  ([README](../README.md) table).

**Dev** (1 run): walking on its own legs PASS (tilt 5.4 deg); camera-guided claw PASS (landing 2.4 mm); VLN PASS (0.9 /
3.4 mm from the plan); brain end to end PASS (delivered 0.9 mm); VLN fetch PASS (1.7 mm / 1.1 mm); landing -> hover abort
PASS (0.687 m); wind hold PASS (1.3 mm mean, 4.1 mm peak, 1.0 N push); palm stop + camera **FAIL** (52 mm slide); VLM
landing check **FAIL**, closed as a negative result.

**Fixes measured before -> after:** CoM balance: drift 3.7 -> 0.44 cm, tilt 1.9 -> 0.3 deg. Desaturating integrator:
touchdown 0.236-0.298 -> <= 0.195 m/s. Palm stop: box pitch 30-86 deg -> -2..+4 deg.

**Stopped by a rule fixed beforehand:** RL gait (best 1.124 vs scripted 1.097 tracking error).

**Drone VLA:** 300 demos, 207 successes kept; 12 000 training steps (loss 0.007); held-out v1 (30 cases x 3 runs): VLA 77/90 vs scripted 52/90, knocked over 19 vs 3 graded after the lift (INC-2026-12-04-03). Round 2 with the fixed pre-close measure + end-to-end missions (held-out v2): grasp VLA 85/90 vs scripted 57/90, end to end 28/30 vs 20/30, but knocked over 3 vs 0 (two placements pushed onto their side): the scripted grasp stays by the pre-registered rule.

---

## 7. Major bugs: symptom -> root cause -> fix -> test

| id | symptom | root cause | fix | test |
|---|---|---|---|---|
| INC-2026-11-28-14 | a standing robot with no command crept ~9 mm/s offline | foot damper integrated explicitly: unstable at dt 2 ms (factor 5.5 > 2) | backward Euler on the body velocity | `test_idle_drift.py` (0.0 mm in 60 s) |
| INC-2026-11-28-15 | 6 m/s wind left the hover 637 mm off and drifting | the plugin is P-only on velocity; our integrator was clipped at 0.5 m/s and gated | wind feed-forward + bounded, saturation-frozen integrator + position hold (`wind_hold`) | `test_wind_hold.py` (3 mm) |
| INC-2026-11-29-02 | the belly camera delivered 0 frames | Gazebo renders cameras only with the Sensors system loaded | added the system to the robot's xacro | `test_box_vision.py` |
| INC-2026-11-29-04 | camera-guided landings 12-32 mm off | each frame was projected with the pose at ARRIVAL, not at capture | frames carry their capture stamp; a pose buffer gives the pose at that time | `test_vision_timing.py` |
| INC-2026-11-29-05 | landings still 14-19 mm off, sliding in -x | the plugin allocates thrust about base_link; the CoM was 2.68 mm ahead | battery moved 17 mm aft (CoM over the rotor centre) | `test_com_allocation.py` |
| INC-2026-11-29-06 | after the CoM fix, landings 20.8 mm off | velocity-integrator windup during "fly to" | anti-windup + land only from a settled hover | `test_velocity_antiwindup.py` |
| INC-2026-11-29-12 | a false "object lost" right after the close | the palm rested on the box during the re-centre; the body turned 8.6 deg | re-centre at a 6 mm gap, then lower 4 mm; hold the body square | `test_palm_stop.py` |
| INC-2026-11-30-02 | touchdown 0.285-0.298 m/s vs a 0.3 limit | anti-windup froze the vertical integrator both ways: descent at the plugin's clamp | desaturating vertical integration (`vi_desaturate`, now ON) | held-out v5 (<= 0.195 m/s) |
| INC-2026-11-30-03 | box lost in flight after a sloppy grasp | the re-centre returned "done" after 3 shifts whatever the residual | end only within 3 mm / 1 deg or fail; separate squaring budget; pre-close check | `test_recentre_budget.py` |
| INC-2026-12-01-01 / -07 | runs refused or lost the GPU lock to another job | the quiet gate ignored RAM; one runner waited for "quiet" before taking the lock | RAM in the gate; take the lock first, then wait | `test_wait_quiet.py` |
| INC-2026-12-03-03 | the VLM landing check said "nothing" on a visible carton; the robot landed on it and rolled | the 3B vision model's false "clear" | closed as a negative result (flag stays off) | held-out frames check |
| INC-2026-12-03-04 | an LLM plan silently dropped "in the trench" and asked for the takeoff yes | grounding checked objects / people / rooms but not landing spots | a named landing spot must be where the call lands (`brain_llm_land_spot_kept`) | `test_brain_llm_land_spot.py` |
| INC-2026-12-03-13 / -14 | VLA demo dev check 1/10 | demo plans asked for box yaws the teacher cannot reach (hip-yaw limit); one Gazebo session reused after failures | plans inside the teacher's IK envelope; a fresh Gazebo stack per episode | `test_vla_teacher_envelope.py` |
| INC-2026-12-04-01 | VLA training loss = NaN from step 1 | the claw opening was NaN in every Gazebo row (wrong plant API) | recorder reads either plant; export refuses non-finite values | `test_vla_nan_fix.py` |
| INC-2026-12-04-02 | VLA inference crashed: tensor size 6 vs 5 | the checkpoint keeps the base model's 6-dim action; our stats are 5-dim | slice to 5 before un-normalising | `scripts/vla_infer_check.py` |

The red-team suites produced many more (INC-2026-12-01-03 to INC-2026-12-03-12): mostly words outside the tables sending a
request to the wrong side; each was fixed by a general rule behind a flag and measured on the NEXT independent suite.

---

## 8. Open limits and future work

* Simulation only; masses and thrust come from datasheets, endurance is an estimate.
* Dev-only features (walking, camera claw, VLN, VLN fetch, landing abort, wind hold) need held-out sets.
* The palm stop with the camera slid 52 mm in its first run (cause not found).
* The brain still misreads new phrasings (12 of 54 per run on v9), almost always as a refusal with no motion.
* The crawl is slow (0.043 m/s) and its torque peaks reach 100 % of the servo rating.
* The grasp teacher only handles small box yaws (<= 5 deg in the demos).
* Next: per-tick traces of the VLA knock-over placements, a fix, a new held-out set; ground commands on the real crawl in Gazebo.

---

## 9. Fifteen likely interview questions

1. **Why not let the LLM plan flights?** Safety must be deterministic and testable. The LLM is only a fallback for phrasing,
   and its output must name exactly what the user said; the same rules then apply.
2. **How do you decide walk or fly?** Hard rules first (people, cap, payload, avoided rooms, battery reserves), then a
   cost of time plus energy priced at 133 s per Wh, and fly only if it saves at least 25 %.
3. **What does "held-out" mean here?** A test scenario committed before any run, never tuned on, run 3 times at the end;
   after its first scored run it is "spent" and used only for regression.
4. **How do you know a fix is real and not overfitting?** Each fix is general (a rule, not a word list for one case) and
   is measured on the NEXT independent held-out suite.
5. **What was the hardest bug?** The landing slide: the multicopter plugin allocates thrust about base_link while the CoM was
   2.7 mm ahead. It was found by logging the flight layer, reproduced offline with the plugin's allocation, and fixed by
   moving the battery.
6. **Why the same interface for mock, numpy and Gazebo?** Logic bugs show up in seconds offline; Gazebo time is spent only on
   physics, and the same mission code runs everywhere.
7. **What happens on e-stop in the air?** An emergency landing, never a motor cut; the router checks e-stop phrases first.
8. **How is the claw kept from dropping things?** "Secured" needs a stall + squeeze + time; slip is detected geometrically;
   opening is refused unless standing with motors off.
9. **Why a palm stop?** The box tipped about the pad line; resting the palm just above the box keeps it square: pitch went
   from 30-86 deg to -2..+4 deg in held-out v4.
10. **What is anti-windup and why did you need it?** An integrator keeps adding error while the actuator is saturated, then
    overshoots. Freezing / desaturating it fixed landing misses and touchdown speed.
11. **How do you handle prompt injection?** The router sends text that looks like a tool result or a rule change to Gurdy
    3.0's handling, which answers it as data; with flight words it gets the flight rules first, and a takeoff still needs a
    spoken yes.
12. **Why did you stop RL for walking?** A stop rule was fixed before the last trial: the RL policy did not beat the scripted
    crawl (1.124 vs 1.097 error), so the scripted crawl is the gait.
13. **How did you train the VLA?** 300 demos from the scripted teacher in Gazebo, 207 ground-truth successes, SmolVLA fine-tune
    for 12 000 steps on a rented RTX 4090; NaN and action-size bugs were found and fixed before inference.
14. **How do you avoid two projects breaking each other's GPU runs?** One shared lock file taken for the whole run by every
    Gazebo / GPU script, plus a quiet-machine gate that also checks RAM.
15. **What would you do next?** Fix the VLA eval's knock-over measure and add per-tick traces, add held-out sets for the dev-only features, find the palm-stop +
    camera slide (log contact forces), and test ground commands on the real crawl.
