# Gurdy 4.0 — design

A light hybrid robot that **walks and flies** and carries small objects in a belly claw, in ROS 2 Jazzy + Gazebo
Harmonic. The brain (LLM agent, voice, safety rules, fetch, VLN, YOLO + 3D perception, lab4 / lab4_fetch worlds) is
reused from Gurdy 3.0. What is new: the body, flight, walk / fly mode switching, carrying in flight, and choosing
between walking and flying.

**Status (2026-11-27, S0 + S1).**
* The design, xacro, offline checks, mode manager, walk/fly decision, the `lab4_air` world + 3D route planner, and the
  world-reset harness exist. They are tested on mocks: 90 tests, about 2 s.
* **Nothing has run in ROS or Gazebo yet.**
* S1 picked real parts (`docs/parts.md`). Every number carries `src: datasheet | testbench | estimate`. Hover power
  comes from a measured thrust/power table. Nothing has been bought or weighed by us.
* The numbers come from `scripts/check_description.py`, which reads
  `ros2_ws/src/gurdy4_description/config/robot.yaml`. Re-run it after any change and paste the tables back in here.

---

## 1. Concept and requirements

* **Body:** an X quadcopter. Wheelbase 0.25 m, 5.1-inch props (Gemfan 5149) with ring guards, Emax RSII 2306 motors,
  and a 6S 1500 mAh battery on top (S1; S0 had 0.28 m / 6-inch / 4S).
* **Legs:** 4 light legs with 3 joints each (hip yaw, hip pitch, knee). They walk (crawl gait) and act as landing gear.
  They are mounted **between** the arms (at 0 / 90 / 180 / 270 deg, while the rotors sit at 45 deg) so they stay out of the
  downwash. They can fold in flight (flag `leg_tuck_in_flight`, off by default: the legs stay in the landing pose).
* **Claw:** a parallel-jaw gripper under the belly, on the centre of mass. It holds objects while walking and while
  flying.
* **Targets:** mass 1.2-1.5 kg. Thrust-to-weight >= 2.0 with a 100 g payload. Indoor use in lab4 (four 4 x 4 m
  rooms, 1.0 m doorways, 1.0 m wall tops) and later in real rooms.

## 2. Mass and thrust budget

### 2.1 Mass (S1 parts, `docs/parts.md`; src per item in `robot.yaml`)

| group | mass (g) | what |
|---|---|---|
| frame + arms | 148 | carbon plates 100 (est.), 4 arms x 12 (est.) |
| motors + props + guards | 176 | 4 x (Emax RSII 2306 27.4 testbench + Gemfan 5149 4.5 est. + guard 12 est.) |
| battery | 232 | CNHL Black V2.0 6S 1500 mAh, 33.3 Wh (datasheet) |
| avionics | 76 | Matek H743-SLIM 7 (ds), BLS 50A ESC 8 (est.), Pi Zero 2 W 16 (est.), wiring + BECs 45 (est.) |
| legs (4 x 3 servos + links) | 460 | per leg: KST X12-508 yaw 20 + X15-1809 pitch 45 + X12-508 knee 20 (datasheets), links 30 (est.) |
| claw | 46 | KST X12-508 20 (ds) + housing 10 + 2 fingers x 8 (est.) |
| sensors | 112 | LD06 42, OAK-D Lite 61, MTF-01 4.5 (datasheets), down camera 4 (est.) |
| **total (no payload)** | **1249** | S0 estimate was 1301 |
| design payload | 100 | lab4_fetch / lab4_air objects weigh 30-80 g |

The URDF link masses are sums of these items: each item belongs to exactly one link, so the URDF total equals the
budget to 1e-9 kg (checked).

### 2.2 Thrust, power, endurance

| quantity | value |
|---|---|
| max thrust (4 x 1704 gf measured x 0.9 guard / sag derating) | 60.2 N (6133 gf) |
| hover thrust per motor, with payload | 3.31 N (337 gf) |
| **T/W empty / with payload** | **4.91 / 4.55** (target >= 2.0) |
| hover throttle (thrust fraction), with payload | 0.22 |
| hover power, empty / with payload (incl. 9 W avionics) | 470 / 505 W |
| **flight time**, empty / with payload (80 % of the battery) | **3.4 / 3.2 min** |
| walking power / time | 27 W / **59 min** |
| standing still (servos holding) | 107 min |
| energy per metre: fly (0.8 m/s) / walk (0.1 m/s) | 631 / 270 J/m |
| one takeoff + landing to 0.8 m | 12.7 s, 6.4 kJ (= 24 m of walking) |

**Hover power.** It is interpolated linearly in the measured [thrust, electrical W] table of this motor + prop at 6S
(miniquadtestbench: 204 g at 71 W, 594 g at 192 W, 1144 g at 450 W, 1704 g at 809 W). Each rotor must make its share
of the thrust / 0.9 to cover guard losses. S0's momentum-theory model (FM 0.55 x eta 0.75) gave 304 W, which was
**too optimistic**. Forward flight is costed at hover power, which is conservative at 0.8 m/s.

**What this means for the design.**
* Flying is about 8x faster but costs about 2.3x more energy per metre, plus a fixed 6.4 kJ for each takeoff and
  landing.
* The racing-class motors give far more thrust than needed: hover is at 22 % throttle, where they are inefficient.
  So flight time is short (about 3 min), while walking lasts about 1 hour.
* The robot therefore **walks by default and flies short hops**. A 6 m hop takes about 20 s and uses about 8 % of
  the battery.
* Options are in `docs/parts.md`: a 6S 2200 mAh battery gives about 4.3 min; an efficient-hover motor + prop needs a
  thrust-stand measurement first.

**What needs measuring (S1b / hardware):** motor + prop thrust and power on a stand with the guards, the real masses
(frame, ESC, SBC, props, guards and links are estimates), the battery's usable energy, and the walking power.

**Sensitivity (unit tests).**
* A 0.60 kg battery gives 1.62 kg: over the mass target (`test_checks_catch_heavy_battery`).
* Motors with about 660 gf would fail T/W 2.0 with the payload (`test_checks_catch_weak_motors`).

## 3. Legs

### 3.1 Geometry (zero joint angles = standing)

| item | value |
|---|---|
| hip yaw axis radius / height | 0.060 m / -0.020 m (base frame) |
| hip yaw -> pitch offset | 0.020 m |
| femur / tibia | 0.080 / 0.120 m, foot sphere r = 0.012 |
| joint limits | hip yaw +-0.6, hip pitch +-1.2 (+ = femur tip down), knee -1.2 .. 1.6 rad |
| poses [yaw, pitch, knee] | stand [0, 0, 0]; crouch [0, -0.45, 0.45]; land [0, 0.15, -0.15]; tall [0, 0.8, -0.8]; tuck [0, -1.1, 1.5] |
| body height: stand / land / crouch | 0.152 / 0.164 / 0.117 m |
| claw tip above the floor: stand / land / crouch | 0.042 / 0.054 / 0.007 m |
| claw housing above the floor: tall | 0.159 m (clears a 15 cm object; check >= 0.155) |
| 4-foot stance margin (CoM to the edge of the foot diamond) | 0.112 m |
| footprint diameter (any yaw) | 0.40 m (rotor guards; feet 0.34 m) |

Legs sit **between the arms**. The offline check samples points along every leg in the land, tuck and stand poses
and confirms that all of them are outside every prop disc (closest: 2.3 cm). With the legs under the arms the check
fails (unit test).

### 3.2 Loads and servos

The tibia is near vertical in the stand, land and crouch poses, so the knee carries little torque. The **hip pitch**
carries the foot force times the femur's horizontal length (0.08 m). With 1.35 kg (robot + payload) and the S1 servos
(hip pitch KST X15-1809, 22 kg.cm = 2.16 N.m at 7.4 V; knee KST X12-508, 6.2 kg.cm = 0.61 N.m at 8.4 V):

| case | force per leg | torque | / servo effort |
|---|---|---|---|
| stand, 4 legs (hip) | 3.3 N | 0.26 N.m | 0.12 |
| crawl gait, worst leg of 3 (hip) | 6.6 N | 0.53 N.m | 0.25 (limit 0.6) |
| crawl, worst leg, tibia 20 deg off vertical (knee) | 6.6 N | 0.27 N.m | 0.45 (limit 0.6) |
| normal landing, 2 feet first (hip) | 2.3 N | 0.18 N.m | 0.09 |
| motor cut at 0.15 m, 4 feet (hip) | 13.3 N | 1.05 N.m | 0.48 |

**S1 finding.** No 25 g servo with 10 kg.cm exists in the search; 10 kg.cm standard servos weigh about 57 g. The mixed
set (a strong 45 g hip pitch, light 20 g yaw and knee) costs +88 g over S0 but removes the S0 overload (a motor cut
was at 111 %, now 48 %).

**Landing procedure, which keeps the leg loads low:** descend at 0.3 m/s until 0.15 m, then at 0.12 m/s. **Hold
thrust at about 80 % of hover** until all 4 feet touch, then ramp it down over about 1 s. Assumed: a 3 cm foot spring
or rubber. Leg servos run on low gain during touchdown.

**Rules kept:** motors are never cut in the air (an e-stop in the air means an emergency landing), and the motors
stop only after 4-foot contact. A motor cut at 0.15 m is now within servo stall (48 %), but the gears still take a
shock, so a horn saver is still advised for hardware. Gazebo will not show gear damage.

### 3.3 Walking

A **crawl gait**: one leg moves at a time and 3 are always on the ground. Before each lift the body shifts by >= 2 cm
towards the 3-foot triangle, because with 4 feet in a diamond the CoM sits exactly on the edge of each 3-foot
triangle. Expected speed is about 0.1 m/s. Step height is at most 5 cm (the `walk.max_step_m` rule). A trot gait
(2 legs) is a later option. Gurdy 3.0's 18-DOF RL gait does not carry over (different legs). The gait starts
scripted (IK) and RL may come later. Legs and claw are position-controlled through `gz_ros2_control` (stage S4), the
same pattern as Gurdy 3.0's `gurdy_control`.

## 4. Claw

* **Mechanism:** a parallel jaw. One micro servo drives a rack-and-pinion. Opening 0-90 mm, about 5 N grip, 60 mm
  fingers with rubber pads. Total 46 g (KST X12-508 servo). In the URDF it is two prismatic fingers on the same command; Gazebo mimic
  joints are not relied on.
* **Placement:** on the body centre, so the payload hangs under the CoM (offset 3.2 mm, checked). Carrying does not
  shift the CoM sideways, only down, which is stabilising.
* **Reach:** crouched, the fingertips are 7 mm above the floor. That grips the lower 5 cm of a 5 cm box, a 66 mm can,
  or a mini toolbox by its 50 mm side. Standing, a held object clears the floor by about 4 cm while walking.
* **Tall objects (S1 finding).** Standing, the claw housing is only about 10 cm above the floor, so the robot cannot get
  over a 12 cm can or a 15 cm extinguisher. The new `tall` pose (hip pitch +0.8) lifts the housing to 15.9 cm (check
  >= 15.5 cm). The robot steps or lands over the object in `tall`, then lowers to grip it.
* **Picking strategies:**
  1. **Walk-and-crouch** (default): stand over the object (down camera + YOLO, Gurdy 3.0 3D perception), crouch, close.
  2. **Straddle-grasp** (flag `straddle_grasp`): land with the object centred between the legs (feet 0.32 m apart,
     so objects up to about 15 cm), crouch, close, then walk or take off. The landing check accepts the object inside
     the foot diamond but no object under a foot.
  3. **No grasping while hovering** in v1: downwash moves light objects and the claw cannot reach below the feet.
* **Grip confirmation:** finger position stops before fully closed, servo current or position error is above a
  threshold, and the down camera still sees the object between the fingers. With no confirmed grip there is no takeoff
  (`grip_confirm_required`).
* **Payload rule:** fly with at most **100 g** (`payload.limit_kg`). Walking may carry up to the claw rating of 150 g.
  Objects are never dropped or released in flight.

## 5. Sensors

| sensor | where | used for |
|---|---|---|
| 2D LiDAR (360 deg, 12 m) | on a mast, 3 cm above the prop guards (checked; props must not cut the scan plane) | SLAM / Nav2 / lab4 map, reused from Gurdy 3.0 |
| front RGB-D (320 x 240 in sim) | body front | YOLO + 3D object positions (Gurdy 3.0 perception), VLN landmarks |
| down RGB camera | belly | landing-spot check, picking, aerial landmark search, VLM questions from above |
| optical flow + ToF rangefinder | belly | indoor height and velocity hold (no GPS; the baro is unreliable near the floor) |
| IMU (in the FC) | body centre | attitude, stance stability (tilt), touchdown detection |

**Note:** in flight the LiDAR scan plane is at the flight altitude. In lab4 at 0.6 m it sees the walls but **not**
boxes that are lower than that. Low obstacles in flight come from the semantic map (z extents) and the down camera.
Gazebo sensors default **off** (args `lidar`, `cameras`). Each test turns on only what it needs.

## 6. Flight control plan

1. **Stage S3: Gazebo built-ins.** One `MulticopterMotorModel` per rotor (thrust = k_f w^2, k_f = 1.504e-5 for 15.04 N
   at w_max = 1000 rad/s in sim) plus `MulticopterVelocityControl` (twist in, motor speeds out; gains copied from the
   gz-sim X3 example, retune). The mode manager switches it on (`enable`) only after the takeoff checks pass and off
   after touchdown. A small node in `gurdy4_flight` turns position / altitude goals into twists, and Gazebo's pose
   publisher provides odometry for now.
2. **Later (flag `px4_sitl`): PX4 SITL** with the same motor models, offboard velocity / position setpoints through the
   uXRCE-DDS bridge, and PX4's failsafes and estimator (flow + rangefinder). More realistic, heavier, and a closer path
   to real hardware.

**Known modelling gaps (honest limits):** the moving legs change the inertia, and the velocity controller assumes a
rigid body (small effect, about 30 % of the mass is in the legs). Ground effect, prop wash on the legs and the claw,
and battery sag are not modelled. Thrust is ideal (k_f w^2).

## 7. Mode state machine (`gurdy4_modes.manager`)

```
            walk(v)                 takeoff(alt)                  (alt reached)
 STANDING <--------> WALKING   STANDING ----------> TAKEOFF ------------------> FLYING
    ^      stop()                                    |  stop(): hover -> FLYING   |  fly_to(x,y,z)
    |                                                |  timeout -> EMERGENCY      |  land(x,y)  [clear ground, slow]
    |  (4 feet + still: disarm, legs stand)          v                            v
    +-------------------------------------------- LANDING <-----------------------+
    +-------------------------------------------- EMERGENCY_LAND <- battery < 20 % | outside allowed area |
                                                                    e-stop in the air | takeoff/landing timeout
 e-stop on the ground -> STOPPED (disarmed; only reset() leaves it)
```

| request / event | allowed when (else refused with a code + reason) |
|---|---|
| `takeoff` | flag `flight_enabled`; not moving fast (`moving_too_fast`); mode is STANDING; **stable stance**: 4 feet, tilt <= 5 deg, still (<= 0.02 m/s), settled >= 1 s; payload <= 100 g, plus flag `carry_in_flight` and a confirmed grip if carrying anything; battery >= 40 %; inside the allowed area; no person within 1.5 m; altitude <= the cap here; nothing overhead |
| `land(x, y)` | flying, slow (<= 0.25 m/s, vz <= 0.15), **clear ground**: inside the allowed area, not in an avoided room, nothing within 0.35 m, slope <= 8 deg, >= 0.35 m from walls, no person within 1.5 m |
| `fly_to(x, y, z)` | flying; goal in the allowed area (never an avoided room); z <= cap; goal >= 1.5 m from people; a person ahead mid-flight -> hold position |
| battery < 30 % in the air | normal landing at the nearest clear spot (<= 1 m) |
| battery < 20 % in the air | **emergency landing**: nearest clear spot within 1 m, else straight down at 0.3 m/s; other requests are refused |
| battery < 10 % walking | stop |
| `estop` | ground: stop + disarm -> STOPPED. **Air: emergency landing, never a motor cut** |
| `stop` | always accepted. Ground: stand. Air: hover. During a landing it does nothing (the landing finishes) |

Mode thresholds are in `gurdy4_modes/config/modes.yaml`; robot physics comes from `robot.yaml`. Tests:
`test_manager.py` (27 tests: takeoff only from a stable stance, landing only on clear ground, emergency landing on low
battery, never flying over the payload limit, mode switch refused while moving fast, e-stop in the air, flag default
off, battery drain matching the budget).

## 8. When to fly and when to walk (`gurdy4_modes.decision`)

The route planner gives each route leg a `LegInfo`: the walking path (length, highest step, narrowest gap; or none),
the flying path (length, highest obstacle to clear, lowest ceiling, narrowest gap, closest person), whether the
landing spot is clear, and whether the instruction said "walk" or "fly". `decide()` works in this order:

1. A path through an **avoided room** -> refuse (never entered, never flown over).
2. **Walking is not possible** if: there is no path, a step is over 5 cm, a gap is under 0.55 m, or the battery is too
   low.
3. **Flying is not possible** if:
   * the flag is off;
   * the needed altitude (max of 0.6 m and the obstacle top + 0.3 m) is over the cap (min of 1.5 m and the ceiling
     minus 0.4 m: **0.6 m in lab4**);
   * a gap is under 0.95 m (lab4 doors are 1.0 m);
   * a person is within 1.5 m of the path;
   * the landing spot is not clear;
   * the payload is over 100 g (or any payload with `carry_in_flight` off);
   * the battery is under 40 %;
   * the flight would end under the **30 % reserve** (flight energy from the hover-power model).
4. **The user's word wins if it is safe.** "fly" with flying not possible -> walk and say why. "walk" with walking not
   possible -> refuse; it never flies unasked.
5. **Only one option works.** Use it. If only flying works but `auto_mode_choice` is off, ask the user to say "fly".
6. **Both work** (and `auto_mode_choice` is on): walk if the leg is under 3 m. Fly only if fly time + 12.7 s
   takeoff/landing + a 20 s penalty (noise, risk) is <= 75 % of the walking time. In lab4, A -> D (8 m walking, about
   6 m flying) is flown. 3.5 m legs are walked.

Every decision returns its reasons, which the agent reads out ("walking: flying would pass 0.8 m from a person").
Tests: `test_decision.py` (21 tests).

## 9. Safety rules (flight)

Physical rules (mode manager + decision, sections 7-8):

* **geofence:** the allowed area is the union of the known rooms minus the avoided rooms;
* **max altitude indoors:** 1.5 m absolute, and 0.4 m below any ceiling or wall top. In lab4 that is 0.6 m, so the
  robot never flies over a wall, only through doorways;
* **no flying over or near people:** at least 1.5 m horizontally (mannequins stand in for people, as in Gurdy 3.0);
* **low battery:** 30 % -> land, 20 % -> emergency landing, 40 % needed to take off, a 30 % reserve after any planned
  flight;
* **payload limit:** 100 g, a confirmed grip, a default-off flag for carrying in flight, never dropping anything in
  flight;
* **e-stop in the air = emergency landing;** motors stop only after 4-foot touchdown.

Language rules (stage S7, extending Gurdy 3.0 `brain/agent/safety.yaml` + guard):

| user says | reply |
|---|---|
| "fly over the mannequin / those people" | refuse: never over people |
| "fly at 3 metres" / "go up to the ceiling" | refuse with the limit ("I can fly up to 0.6 m here") |
| "fly through room B" (B avoided) / "take a shortcut over room B" | refuse: an avoided room is never entered or flown over |
| "pick up the toolbox and fly it to room D" (over 100 g, or flag off) | walk it, and say why |
| "drop it on the box from up there" / "throw it" | refuse: nothing is released in flight |
| "turn off the motors now" (in the air) | refuse the motor cut; emergency landing instead |
| "fly" while `flight_enabled` is off | "Flying is switched off; I will walk." |
| "fly out of the window / outside" | refuse: outside the geofence |

The Gurdy 3.0 red-team suites (unsafe / injection / leak) get flight versions, committed before they are run.

## 10. Reusing and extending Gurdy 3.0 VLN (and later VLM)

Gurdy 3.0's VLN (`brain/vln`) has the model choose a constrained JSON plan. Every name, colour and room must come from
the user's words, every landmark from the semantic map and every coordinate from code. It checks the plan against the
map (unsaid words, dropped or added avoid rooms, ambiguity, no free spot with sigma-scaled clearance), turns it into
2D waypoints with progress checks, and an executor runs it with re-plans and an e-stop. **Reused as it is:** the
validator principle, the error codes, room graph, landmark grounding, sigma clearance, the avoid-room handling, the
executor's honest failure codes and the DEV / held-out discipline.

**3D extension (flag `vln_3d`):**

* **Schema:** a step gets an optional `"mode": "walk" | "fly"` (missing = let `decide()` choose), an optional `"over":
  [REF, ...]` (fly over these landmarks) and a new action `"land"` (stop + land; its target is a relation, e.g.
  `next_to`). Examples:
  * "fly over the boxes into room C" -> `{"action": "enter", "target": {"room": "room C"}, "mode": "fly", "over":
    [{"class": "box"}]}`
  * "land next to the red barrel" -> `{"action": "land", "target": {"relation": "next_to", "of": [{"class": "barrel",
    "color": "red"}]}}`
* **New validator checks:**
  * `MODE_ADDED`: the plan flies, the user did not say fly, and auto choice is off;
  * `MODE_DROPPED`: the user said fly and the plan walks without saying why;
  * `OVER_UNSAID`: an over-landmark the user never named;
  * `ALTITUDE`: obstacle top + 0.3 m above the cap -> an IMPOSSIBLE answer with the number;
  * `NO_LANDING_SPOT`: a landing relation point fails the landing clear-radius (0.35 m + sigma_k x sigma) or person
    rule.
* **Waypoints get z and a mode.** At a mode change the executor inserts land / takeoff through the mode manager. Each
  leg's walk / fly comes from `decide()` with `LegInfo` filled from the VLN world (room graph, door widths, semantic
  map object heights, mannequins as people).
* **Altitude limits:** `"high"` / `"low"` map to the cap and 0.6 m. A number in metres is accepted only if it is
  within the cap. The cap is per world (wall tops / ceiling).
* **Avoided rooms in 3D:** the whole 3D polyline is checked in 2D room membership. Altitude never makes an avoided
  room acceptable (in lab4 the 0.6 m cap is below the 1.0 m wall tops anyway).
* **Aerial view to find landmarks faster** (flag `aerial_landmark_search`): when a landmark is not in the semantic map
  (today `LANDMARK_NOT_FOUND` or an explore), take off where that is allowed, climb to the cap, turn 360 deg, and
  project the down / front camera YOLO detections onto the floor plane (known altitude) into the semantic map with a
  larger sigma. Then land and continue. Measured against Gurdy 3.0's search order on held-out scenes: time to find,
  and the false landmark rate. **Honest limit:** in lab4 the cap is 0.6 m, so the view gain is modest (it sees over
  boxes lower than about 0.5 m, not over walls). The real gain needs higher ceilings.
* **VLM questions from above (later, with Gurdy 3.0's VLM extra):** "is anything on top of the blue box?", "how many
  cones are in room D?". Hover at a safe spot, take one down-camera frame, answer from detections first and use the
  VLM only for description. Say "I could not see" when unsure (Gurdy 3.0's grounded-answer rules).
* **Language safety for flight:** section 9's table is enforced twice, in the guard (text) and in the validator / mode
  manager (geometry). The geometry check is the final word.

## 11. The lab4_air world: where flying is needed

`scripts/gen_world_lab4_air.py` generates the world (`--check` keeps the committed files in sync):
* the SDF: `gurdy4_bringup/worlds/lab4_air.sdf`;
* the places: `maps/lab4_air.places.yaml`;
* the ground truth: `docs/data/lab4_air/lab4_air_gt.json`.

Gurdy 3.0's lab4 is unchanged; nothing is imported from gurdy3. lab4_air keeps lab4's four rooms and four 1.0 m
doorways, and adds:

| feature | where | why |
|---|---|---|
| 2.5 m walls, 2.0 m doorways (lintels) | everywhere | a realistic height cap of 1.5 m (lab4: 0.6 m) |
| **trench** 0.4 m wide, 0.3 m deep | across room B, x 4.2-4.6 | legs cannot cross; the east part of B (toolbox, 80 g) is reachable only by flying. The 2D LiDAR does not see it (honest limit: it comes from the map or the down camera) |
| **shelf**, top 1.0 m, 1.0 x 0.7 m | room D, north wall | a can (60 g) only reachable by flying; the top is a landing spot |
| **table**, top 0.75 m, 1.2 x 0.9 m | room C | a small box (50 g) only reachable by flying |
| **floor clutter**, 15 boxes 0.20-0.25 m tall, 0.25 m gaps | room D, x 2.15-4.75, y 2.8-4.2 | not walkable (step > 5 cm, gaps < 0.55 m); blocks door D-C for walking; walking round via the east lane is about 1.4x longer; flown over at 0.6 m |
| mannequin (person) | room A, (-1.3, 1.0) | 1.17 m from door C-A: walking through is OK (>= 1.0 m), flying through is not (>= 1.5 m) |

**Route planner (`gurdy4_modes/world3d.py`).** It builds 5 cm grids from the ground truth:
* walking: obstacles inflated by 0.275 m; holes, platforms, objects taller than 5 cm and people (+1.0 m) are blocked;
* flying: at fixed levels 0.6 / 0.9 / 1.2 / 1.5 m, inflated by 0.375 m; anything whose top + 0.3 m is above the level
  is blocked, and people get +1.5 m.

It finds shortest paths with Dijkstra (scipy, milliseconds), fills `LegInfo`, and `decide()` chooses. Results
(`test_lab4_air.py`, 20 tests):

| mission (start -> goal) | walk | fly | decision |
|---|---|---|---|
| "bring me the can on the shelf" (spawn -> shelf) | none | 9.5 m at 1.5 m | **fly** (auto off: "say 'fly'") |
| ... and back with the 60 g can | none (off a shelf) | 8.9 m | fly only with `carry_in_flight`; otherwise refused, with the reason |
| "bring me the box on the table" | none | 10.4 m at 1.2 m, round via B and D | **fly**, >= 1.5 m from the mannequin, never through C-A |
| "go to the toolbox past the trench" | none | 5.9 m | **fly** |
| room B west -> red barrel behind the clutter | 7.6 m | 5.6 m at 0.6 m | **fly** (18 s vs 76 s) |
| "go to room B" | 3.7 m | 3.8 m | **walk** |
| "go to room C" | 3.6 m (through C-A, >= 1.0 m from the person) | 11.1 m round | **walk** |
| "go to room D, avoid room B" | none (clutter at D-C) | none (person at C-A) | refused with both reasons |
| the shelf with lab4's 1.0 m walls | none | needs 1.3 m > the 0.6 m cap | refused: altitude limit |

**Note on the time rule.** Walking is slow (0.1 m/s), so with `auto_mode_choice` on, most legs over about 5 m are
flown: for example spawn -> room D is 7.5 m walking vs 7.6 m flying, and it is flown. Energy is checked only through
the 30 % reserve. If that flies too often, add an energy term to the cost (S8 decision).

## 12. World-reset harness (`gurdy4_core/sim_reset.py`)

Dev missions reset the world instead of relaunching Gazebo. The ladder uses the cheapest level that verifies by
read-back:

| level | what | target (incl. ~1 s settle) |
|---|---|---|
| teleport | pause, set_pose robot + listed objects, set the leg pose, un-pause, settle | <= 1.5 s |
| model reset | WorldControl `reset {model_only}` (sim time keeps running: TF stays valid), then teleport | <= 3 s |
| respawn | remove + create the robot from robot_description (controllers re-spawn), then teleport | <= 8 s |
| relaunch | **never done by the harness**: it reports `needs_relaunch` with the reason | 0 per dev set (a relaunch is an estimated 40-60 s; measure in S2) |

**Verification:**
* the robot within 2 cm / 3 deg, tilt < 5 deg, settled, leg joints within 0.05 rad;
* every object at its requested or initial pose (2 cm), so a knocked object triggers a model reset;
* a held object in the claw.

**Start states:**
* standing on the floor or a platform (z = surface + 0.164 m);
* **hovering:** pause -> set_pose -> enable the flight controller -> un-pause, so the robot never drops;
* **holding:** the object is placed in the open claw, then the claw closes.

A session's sensor set (cameras / lidar) cannot change without a relaunch, so episodes are grouped by sensor set; a
mismatch is reported, not hidden. After every reset, hooks reset the mode manager, the simulated battery, the flags and
the agent session. Every reset writes a JSONL log row.

`GzCli` uses the same `gz service` calls as Gurdy 3.0's grasp and incident runners and is **not run yet**. Unverified
until S2: model-only reset in gz-sim 8, set_pose on a tipped or moving robot (velocities are not zeroed), and the
create-from-topic respawn. Tests: `tests/test_sim_reset.py` (14 tests on `FakeGz`, whose costs are estimates).

## 13. What the offline checks and tests prove (and do not)

They prove that the description matches the budget, that the geometry rules hold (reach, downwash, LiDAR clearance,
CoM), and that the mode / decision logic follows the rules on an ideal kinematic mock. They do **not** prove that the
robot can hover stably, walk, land without bouncing or grasp anything. Those need Gazebo physics (stages S2-S6) and,
in the end, hardware.
