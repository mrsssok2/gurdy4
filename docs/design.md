# Gurdy 4.0 — design

A light hybrid robot that **walks and flies** and carries small objects in a belly claw, in ROS 2 Jazzy + Gazebo
Harmonic. The brain (LLM agent, voice, safety rules, fetch, VLN, YOLO + 3D perception, lab4 / lab4_fetch worlds) is
reused from Gurdy 3.0. What is new: the body, flight, walk / fly mode switching, carrying in flight, and choosing
between walking and flying.

**Status (2026-11-27, prep day).** Design, xacro, offline checks, mode manager and decision logic exist and are tested
on mocks (55 tests, about 1 s). **Nothing has run in ROS or Gazebo yet.** All masses, thrusts and powers below are
**estimates** for classes of parts (no parts bought, none weighed, no thrust stand). The numbers come from
`scripts/check_description.py`, which reads `ros2_ws/src/gurdy4_description/config/robot.yaml`. Re-run it after any
change and paste the tables back in here.

---

## 1. Concept and requirements

* **Body:** an X quadcopter. Wheelbase 0.28 m, 6-inch props with ring guards, 4S battery on top.
* **Legs:** 4 light legs with 3 joints each (hip yaw, hip pitch, knee). They walk (crawl gait) and act as landing gear.
  They are mounted **between** the arms (at 0 / 90 / 180 / 270 deg, while the rotors sit at 45 deg) so they stay out of the
  downwash. They can fold in flight (flag `leg_tuck_in_flight`, off by default: the legs stay in the landing pose).
* **Claw:** a parallel-jaw gripper under the belly, on the centre of mass. It holds objects while walking and while
  flying.
* **Targets:** mass 1.2-1.5 kg. Thrust-to-weight >= 2.0 with a 100 g payload. Indoor use in lab4 (four 4 x 4 m
  rooms, 1.0 m doorways, 1.0 m wall tops) and later in real rooms.

## 2. Mass and thrust budget

### 2.1 Mass (from `robot.yaml`; part classes, not specific products)

| group | mass (g) | what |
|---|---|---|
| frame + arms | 180 | carbon plates 110, 4 arms x 17.5 |
| motors + props + guards | 236 | 4 x (2306-class motor 38 + 6-inch prop 6 + ring guard 15) |
| battery | 240 | 4S 2200 mAh LiPo, 32.6 Wh |
| avionics (FC, ESC, SBC, wiring) | 130 | FC + IMU + baro 10, 4-in-1 ESC 25, small SBC 45, wiring + BECs 50 |
| legs (4 x 3 servos + links) | 372 | per leg: hip yaw micro servo 13, bracket 8, 2 x 25 g servos (>= 10 kg.cm), femur 10, tibia + foot 12 |
| claw | 43 | micro servo + rack-and-pinion housing 27, 2 fingers x 8 |
| sensors | 100 | 2D LiDAR 45, front RGB-D 40, down camera 5, optical flow + ToF 10 |
| **total (no payload)** | **1301** | |
| design payload | 100 | lab4_fetch objects weigh 30-80 g |

The URDF link masses are sums of these items: each item belongs to exactly one link, so the URDF total equals the
budget to 1e-9 kg (checked).

### 2.2 Thrust, power, endurance

| quantity | value |
|---|---|
| max thrust (4 x 900 gf, derated) | 35.3 N (3600 gf) |
| hover thrust per motor, with payload | 3.44 N (350 gf) |
| **T/W empty / with payload** | **2.77 / 2.57** (target >= 2.0) |
| hover throttle (thrust fraction), with payload | 0.39 (want <= 0.5 for control margin) |
| payload at which T/W = 2.0 (thrust bound only) | 499 g (the real limit is the claw and the rules: 100 g) |
| hover power, empty / with payload (incl. 8 W avionics) | 273 / 304 W |
| **flight time**, empty / with payload (80 % of the battery) | **5.7 / 5.1 min** |
| walking power / time | 26 W / **60 min** |
| standing still (servos holding) | 112 min |
| energy per metre: fly (0.8 m/s) / walk (0.1 m/s) | 380 / 260 J/m |
| one takeoff + landing to 0.8 m | 12.7 s, 3.8 kJ (= the energy of 15 m of walking) |

Hover power uses momentum theory: P = T^1.5 / sqrt(2 rho A) per rotor, divided by (figure of merit 0.55 x
motor/ESC efficiency 0.75). Forward flight is costed at hover power, which is conservative at 0.8 m/s.

**What this means for the design.** Flying is about 8x faster but costs about 1.5x more energy per metre, plus a
fixed 3.8 kJ for each takeoff and landing. The battery gives about 5 minutes of flight or about 1 hour of walking.
So the robot **walks by default and flies for short hops** that save a lot of time or that walking cannot do (section
8).

**What needs measuring (stage S1 / hardware):** the motor + prop thrust on a stand (the 900 gf derating assumes
1000-1100 gf datasheet values for this class, minus 5-10 % for guards and battery sag), real servo masses and
torques, the battery's mass and usable energy, and the walking power.

**Sensitivity.** If both leg servos per leg weigh 30 g instead of 25 g, the total rises by 40 g and T/W with payload
drops to 2.50. A 0.60 kg battery (about 2.5x the energy) gives 1.66 kg and T/W 2.04: the offline checks flag the mass
target and the walking torque. A 0.80 kg battery fails T/W (unit test `test_checks_catch_heavy_battery`).

## 3. Legs

### 3.1 Geometry (zero joint angles = standing)

| item | value |
|---|---|
| hip yaw axis radius / height | 0.060 m / -0.020 m (base frame) |
| hip yaw -> pitch offset | 0.020 m |
| femur / tibia | 0.080 / 0.120 m, foot sphere r = 0.012 |
| joint limits | hip yaw +-0.6, hip pitch +-1.2 (+ = femur tip down), knee -1.2 .. 1.6 rad |
| poses [yaw, pitch, knee] | stand [0, 0, 0]; crouch [0, -0.45, 0.45]; land [0, 0.15, -0.15]; tuck [0, -1.1, 1.5] |
| body height: stand / land / crouch | 0.152 / 0.164 / 0.117 m |
| claw tip above the floor: stand / land / crouch | 0.042 / 0.054 / 0.007 m |
| 4-foot stance margin (CoM to the edge of the foot diamond) | 0.112 m |
| footprint diameter (any yaw) | 0.45 m (rotor guards; feet 0.34 m) |

Legs sit **between the arms**. The offline check samples points along every leg in the land, tuck and stand poses
and confirms that all of them are outside every prop disc (closest: 2.3 cm). With the legs under the arms the check
fails (unit test).

### 3.2 Loads and servos

The tibia is vertical in the stand, land and crouch poses, so the knee carries almost no torque there. The **hip
pitch** carries the foot force times the femur's horizontal length (0.08 m). With 1.4 kg (robot + payload):

| case | force per leg | hip torque | / servo effort (10 kg.cm = 0.98 N.m) |
|---|---|---|---|
| stand, 4 legs | 3.4 N | 0.27 N.m | 0.28 |
| crawl gait, worst leg of 3 | 6.9 N | 0.55 N.m | 0.56 (limit 0.6) |
| normal landing, 2 feet first | 2.4 N | 0.19 N.m | 0.20 |
| motor cut at 0.15 m, 4 feet | 13.7 N | 1.09 N.m | **1.11: over** |

The first pass used 8 kg.cm servos, which put the crawl stance at 70 % of stall. That is why `robot.yaml` asks for
>= 10 kg.cm (25-30 g class at 7.4 V).

**Landing procedure, which keeps the leg loads low:** descend at 0.3 m/s until 0.15 m, then at 0.12 m/s. **Hold
thrust at about 80 % of hover** until all 4 feet touch, then ramp it down over about 1 s. Assumed: a 3 cm foot spring
or rubber. Leg servos run on low gain during touchdown.

**Accepted risk:** cutting the motors at 0.15 m overloads the hip servos (111 %). Rules: motors are never cut in the
air (an e-stop in the air means an emergency landing), and the motors stop only after 4-foot contact. The hardware
needs a horn saver / clutch on the hip pitch servos. Gazebo will not show gear damage; this is a hardware-only risk.

### 3.3 Walking

A **crawl gait**: one leg moves at a time and 3 are always on the ground. Before each lift the body shifts by >= 2 cm
towards the 3-foot triangle, because with 4 feet in a diamond the CoM sits exactly on the edge of each 3-foot
triangle. Expected speed is about 0.1 m/s. Step height is at most 5 cm (the `walk.max_step_m` rule). A trot gait
(2 legs) is a later option. Gurdy 3.0's 18-DOF RL gait does not carry over (different legs). The gait starts
scripted (IK) and RL may come later. Legs and claw are position-controlled through `gz_ros2_control` (stage S4), the
same pattern as Gurdy 3.0's `gurdy_control`.

## 4. Claw

* **Mechanism:** a parallel jaw. One micro servo drives a rack-and-pinion. Opening 0-90 mm, about 5 N grip, 60 mm
  fingers with rubber pads. Total 43 g. In the URDF it is two prismatic fingers on the same command; Gazebo mimic
  joints are not relied on.
* **Placement:** on the body centre, so the payload hangs under the CoM (offset 1.9 mm, checked). Carrying does not
  shift the CoM sideways, only down, which is stabilising.
* **Reach:** crouched, the fingertips are 7 mm above the floor. That grips the lower 5 cm of a 5 cm box, a 66 mm can,
  or a mini toolbox by its 50 mm side. Standing, a held object clears the floor by about 4 cm while walking.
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

1. **Stage S3: Gazebo built-ins.** One `MulticopterMotorModel` per rotor (thrust = k_f w^2, k_f = 8.83e-6 for 8.83 N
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

## 11. What the offline checks and tests prove (and do not)

They prove that the description matches the budget, that the geometry rules hold (reach, downwash, LiDAR clearance,
CoM), and that the mode / decision logic follows the rules on an ideal kinematic mock. They do **not** prove that the
robot can hover stably, walk, land without bouncing or grasp anything. Those need Gazebo physics (stages S2-S6) and,
in the end, hardware.
