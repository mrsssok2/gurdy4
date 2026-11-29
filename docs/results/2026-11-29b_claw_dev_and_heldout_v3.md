# 2026-11-29 afternoon: claw dev run with the new logging + held-out claw v3

Queued under `~/projects/.gpu_lock` behind Gurdy 3.0's `overnight_1129` (pid 784571, held the lock 13:12-14:52 UTC);
one lock hold for the whole chain (owner `gurdy4:claw_dev_then_v3`). Code a6af578: CoM balance, velocity-integrator
anti-windup + land from a settled hover (f581b72, first time in Gazebo), box-in-claw logging (c6e17bd). Flags per run:
`leg_step_sequence`, `claw_coupled`, `claw_recentre` (as for v2). Thresholds unchanged. Held-out v3 committed in
4c33e3f before any run; v3 was gated on the dev run completing with the box secured, not dropped and delivered.

## Dev run (dev scenario, box (1.5, 0.0)): PASS
`results/claw_mission_test/20261129_145252`: landing over the box 1.4 mm, delivered 18.8 mm, touchdown 0.237 m/s,
tilt 12.1 deg, secured, no drop, 62.8 s. Gate: YES.

## Held-out v3 (box (-1.7, -0.8), home (0.9, -0.6)): **2 / 3 PASS**

| try | result | landing over box | delivered | touchdown | dir |
|---|---|---|---|---|---|
| 1 | PASS | 3.7 mm | 27.0 mm | 0.238 m/s | `20261129_145426` |
| 2 | PASS | 3.2 mm | 23.3 mm | 0.238 m/s | `20261129_145602` |
| 3 | FAIL: box lost at takeoff | 2.8 mm | - | 0.259 m/s | `20261129_145739` |

Landing over the box: mean 3.2 mm, range 2.8-3.7 mm (all 3 tries; held-out v2 on the balanced robot before the
integrator fix: 20.8 / 17.7 mm). Delivered (passes): mean 25.2 mm, range 23.3-27.0. Mission time 64.1 / 64.8 s.
The summaries say `"heldout": false`: a label bug only (INC-2026-11-29-08, fixed 82f34b9); the box spawn lines in
run.log show the v3 scenario ran.

## Try 3 failure: what the new logging shows
Box offset in the body frame (`box_bx/by/bz`, matched to the box odometry stamp) and box attitude relative to the body:

* grasp at 27.4 s: box centre 96 mm below base_link (finger tips at 110 mm: 39 mm of the 50 mm faces between the
  pads), opening 50.0 mm, box level;
* legs land (27.4-35.2 s, single-leg phases): the box sinks to 111 mm and pitches up to +19 deg about the
  pad-to-pad axis (body y);
* takeoff leg phase (36.2-44.0 s): at 37.7 s, during a leg move, the pitch flips +11 -> -22 -> -31 deg in 0.3 s;
  sunk to 117 mm at liftoff (44.25 s);
* climb: pitch -31 -> -43 -> -56 deg and sink 118 -> 130 mm in 0.6 s (5 mm of face left between the tips), then
  "lost" at 44.9 s (opening 50 -> 43 -> 31 mm).

The same two motions are in every run, including the passes (pitch range / deepest sink while holding):
dev 32 deg / 106 mm, v3-1 86 deg / 129 mm, v3-2 60 deg / 129 mm, v3-3 59 deg / 130 mm (lost). The box pivots
freely about the pad axis and creeps down through the pads; try 3 lost it because the sink reached the finger tips
during the climb. Box roll / yaw relative to the body stayed within a few degrees.

**Root cause: NOT found (partial).** The mechanism is measured: pivot about the pad axis + downward creep to the
finger tips. Why an 80 g box (0.8 N) creeps under a 5 N squeeze per pad (mu 1.0 on the box) is not explained by the
logs: the friction capacity should be ~12x the load. The finger-effort columns that should have answered that are
0 in every sample (INC-2026-11-29-09: no joint_state_broadcaster; and the joint effort would be the controller's
command anyway, not the contact force). Candidates, all untested: the real pad normal force is far below 5 N
(coupling spring / effort limit split), the box-box contact is a few corner points so the friction torque about
the pad axis is ~0, or the contact solver's slip under oscillating load. Nothing was changed for it. Held-out v3 is
now spent (2/3 reported); a fix needs a new held-out set.

## Not run / open
* the pad contact force (needs a contact sensor on the pads, logging only; proposal);
* the landing settle events ("settled over ... after t s") go to the manager's event list but are not saved in
  summary.json; the landing numbers above are the evidence for f581b72.

## Evening: pad contact logging (INC-2026-11-29-09 / -10)
* Finger efforts replaced by contact sensors on the finger pads (573eca7, logging only, `pad_contacts:=true` for claw
  runs). Claw dev run `results/claw_mission_test/20261129_164632` (dev scenario): **PASS** (landing 1.7 mm, delivered
  24.9 mm, touchdown 0.238 m/s, 61.4 s; the box again tipped -39..+39 deg and sank to 123 mm), but every pad column
  was blank.
* Diagnostic `scripts/pad_contact_diag.sh` (~1 min under the lock; `results/pad_contact_diag/`): Gazebo published
  the contacts on the scoped default topic, because the Contact system ignores a sensor-level `<topic>`
  (INC-2026-11-29-10). The topic is now in `<contact><topic>`; the re-run receives messages in Gazebo and in ROS.
  (One diagnostic hung on its crouch commands and held the lock 10 min until its timeout; fixed with one timed
  publisher.)
* First measured contact (robot crouched on the floor, claw closed at -5 N): **4 points per pad at the corners of a
  20 x 34 mm patch, squeeze 4.44 N per pad** (claw_u -5.0 N), the pads lifting 0.784 N (the box weight). Static, on the
  ground only: not yet what happens during the leg moves or the climb.
* The trace now writes pad states (`no_sensor` / `no_messages` / `contact` / `no_contact`) and message counts instead
  of blank cells; the pad z force sign is fixed (gz `body_1_wrench` = force of the pad ON the box).
* NOT RUN: a claw dev run with the fixed sensor (queued for 2026-11-30, `scripts/queue_claw_pads_dev.sh`).
