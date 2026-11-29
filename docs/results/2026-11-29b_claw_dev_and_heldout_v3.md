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

* grasp at 27.4 s: box centre 96 mm below base_link (finger tips at 110 mm: 34 mm of the 40 mm tall faces between
  the pads; corrected 2026-11-29 night, the first version of this doc used a 50 mm box height: the box is
  50 x 50 x 40 mm), opening 50.0 mm, box level;
* legs land (27.4-35.2 s, single-leg phases): the box sinks to 111 mm and pitches up to +19 deg about the
  pad-to-pad axis (body y);
* takeoff leg phase (36.2-44.0 s): at 37.7 s, during a leg move, the pitch flips +11 -> -22 -> -31 deg in 0.3 s;
  sunk to 117 mm at liftoff (44.25 s);
* climb: pitch -31 -> -43 -> -56 deg and sink 118 -> 130 mm in 0.6 s (at 130 mm the box top is AT the finger tips: no face left), then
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

**Correction (2026-11-29 night): the box is 50 x 50 x 40 mm** (`box_80g.sdf`), not a 50 mm cube. With 40 mm the model
and Gazebo agree within 1.3 mm (floor 116 mm below base_link in the crouch, finger tips 6 mm above it); the box top is
26 mm under the palm (not 21), and the palm stop needs fingers <= 38 mm (not 48) and a crouch ~25 mm lower. The pad
overlap areas, contact-centroid heights and holding torques computed with 50 mm (scratch analysis, quoted in the
reports of 2026-11-29 afternoon) are off by that 10 mm; the measured offsets, attitudes and timings are unchanged.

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

## Night: claw dev run with working pad sensors (`results/claw_mission_test/20261129_180555`)
Dev scenario, code 61fe3e9, under the lock (blocking wait). **PASS**: landing 2.5 mm, delivered 21.8 mm, touchdown
0.294 m/s (limit 0.3), 62.5 s. Pad messages: 27 885 / 27 889 (100 Hz while touching); states no_messages before the
grasp, contact from the grasp to the release.

| phase (holding) | points per pad l / r (median) | squeeze l / r (median, min) | spread (left pad) | box pitch | box centre |
|---|---|---|---|---|---|
| grasp + raise | 2 / 2, one vertical line (x spread 0, z 34 mm) | 4.43 / 4.42 N | z 34 mm | 0..3 deg | 96 mm |
| legs land (one leg at a time) | 2 / 2 .. 1 / 2 | 4.44 / 4.42 N (3.92 / 3.83) | z 19 mm (often 0) | -12..+22 deg | 96 -> 112 mm |
| takeoff legs | **1 / 1** | 4.44 / 4.43 N (3.75 / 3.95) | 0 | -35..+11 deg | 114 -> 119 mm |
| climb, flight, landing | 2 / 1 (right pad: one point AT the finger tip, z -110 mm) | 4.44 / 4.44 N | x 20 mm, z 11 mm | -30..-27 deg | 119 -> 120 mm |

* **Squeeze = 4.42-4.45 N per pad in every phase** (claw_u -5.0 N; 89 %; brief minimum 3.75 N). Not low, not dropping
  before any tipping event: the "low squeeze" candidate is ruled out.
* **The pads touch the box at 1-2 points, not over a patch.** At the grasp: one vertical line at one pad edge (the
  box sits 0.09 deg off square in yaw: in a rigid contact model any misalignment leaves an edge). From the takeoff leg
  phase on: one point per pad, while the box rolls 0.8 (max 3.3) and then 4.6 deg relative to the body and the opening
  grows to 50.8-51.3 mm (wedged on its edges).
* **All 12 tipping events (> 100 deg/s) happen on the ground** (legs land, takeoff legs) **with 1-2 points per pad and
  the full squeeze**, and each one in legs land is a step in the sink (96 -> 99 -> 100 -> 103 -> 109 -> 112 mm): the box
  pivots about the line through the two contact points and slips down as it does. **None in the climb** (pitch held at
  -27..-30 deg in the air): the climb-out is not the driver in this run.
* **z forces: NOT usable.** In a steady hover (vz ~ 0) the per-pad z forces sum to -5.5..-5.7 N (the box weighs 0.785
  N) and flip sign between 50 ms samples. The static diagnostic summed to the weight exactly; with 1-2 point contacts
  Gazebo's reported tangential forces are not physically consistent. The normal force (squeeze) is consistent.
* Supports: a fix against the **pivot on point contacts**, not the squeeze or the climb. Option 2 (palm stop; needs
  fingers <= 48 mm + a lower crouch) blocks the pitch whatever the pad contact is; option 3 (two bumps per pad) adds a
  lever only while both bumps touch, which a 0.1-3 deg misaligned box in this rigid contact model does not guarantee.
  One dev run: an indication, not a result. No fix applied.

## Night: first palm-stop claw dev run (`results/claw_mission_test/20261129_183245`): FAIL, held-out v4 NOT RUN
`CLAW_PALM_STOP=1 scripts/claw_mission_test.sh` at 0540e5e, dev scenario, under the lock. Landing over the box 0.9 mm,
touchdown 0.291 m/s (limit 0.3; watch item), crouch body 90.0 mm (model 92.0). Failed at 28.35 s: "legs land: object
lost from the claw" (INC-2026-11-29-12): a **false "lost"**. The re-centre in the lower crouch yawed the body +8.6 deg;
the claw closed on the box 10.9 deg off square (stalled at 54.7 mm); when the raise lifted it off the floor the squeeze
turned it square and the opening fell to 50.6 mm, > slip_m 4 mm under the secured opening. The box was still held:
offset in the body frame -70.0 -> -70.2 mm over a 76 mm lift (no sink), pitch +-0.6 deg (no tipping), both pads in
contact (2 / 2 points, 4.3-4.5 N). Short evidence (1 s of holding, before any leg move or flight): not a palm-stop
result. Per the instruction (dev run must pass first) held-out v4 was not run; nothing changed.

### Re-centre twist: root cause and fix (CPU, INC-2026-11-29-12)
* Replay of the 3 shifts on the trace: the commands were pure translations and were tracked; every planted foot slid
  11-25 mm in a rotation pattern (normal crouch: <= 3 mm). The body sat at 0.0900 m = the palm ON the box (model gap 2 mm,
  Gazebo 1.4 mm lower at rest + 0.6 mm while shifting); the box did not move: the body turned about it.
* Fix (flag claw_palm_stop only): the crouch / re-centre at a 6 mm palm gap (body 96.0 mm), then a new step "lower to
  the palm" (4 mm, all feet planted, IK) to the 2 mm gap before the close; the re-centre also holds the body square to
  the box (its yaw mod 90 deg, else the start yaw; <= 4 deg per step, done within 1 deg). Replay from the trace's state
  at the re-centre start: < 1 deg and < 3 mm in <= 3 steps (planted feet, kinematic: not a Gazebo result). From the
  slipped state at 26.8 s the legs are wound up (hip yaw 0.244 rad) and the step refuses (joint limit) instead of closing
  off square. Leg rotation range from a fresh crouch: +-21.5 deg (0.028 rad hip yaw per degree).
* Claw logic (proposal only, the 4 mm rule unchanged): "secured" at an opening > ~3 mm over the known object width means
  a corner grasp: re-open and re-align, or mark it not seated; when the opening drops but ends in a new stall with the
  squeeze maintained (box squaring up), re-baseline the hold opening instead of declaring a slip. A real slip still ends
  in a squeeze drop, a closed-empty claw, or an opening under the object width - slip_m. On hardware the servo current
  gives the squeeze continuously.
