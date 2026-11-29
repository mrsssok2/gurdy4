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
