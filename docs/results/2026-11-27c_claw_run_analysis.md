# Claw run 2026-11-27 13:41 (gazebo_retest): analysis (CPU only)

Run: `results/claw_mission_test/20261127_134109`.
* **What worked:** the legs reached the landing pose (new X15-1809 knees + body-shift sequence), the takeoff, the flight
  and the landing over the box (7.9 mm off).
* **FAIL:** "claw closed on nothing", motors_off_in_air 103, touchdown 0.303 m/s.
* first_flight and mode_switch PASS in the same retest.
* That run logged only summaries (no per-sample trace), so the evidence is the mission log + diagnostics + offline
  replays of the same code.

## 1. motors_off_in_air = 103: a state-estimate bug, NOT a motor cut

* **When the motors were disarmed:** only once, when the manager saw 4 feet and z <= 1 mm at "landing -> standing".
  They were never re-armed; the mode log ends there.
* **Where the 103 samples came from:** the grader counts a sample when z > 2 cm and disarmed. The z it read came from
  the Gazebo backend as base z minus the standing height of the TARGET pose. During the land -> crouch leg
  sequence (6.95 s, 139 samples), the target is crouch (0.117 m) while the body is still at land height (0.164 m).
  The standing robot therefore read 2-5 cm "airborne".
* **Proof by replay:** the same sequence, offline, with the same estimate gives **102** such samples (Gazebo: 103).
* **Fix (test first):** feet heights now come from **forward kinematics of the measured joints** + odometry height and
  attitude, cached per sample (~7 ms per 50 ms tick). The contact count is per foot.
* **The grader rule is unchanged.** New tests: the replayed crouch counts 0; a disarmed robot 30 cm up still counts.

## 2. "Claw closed on nothing" with a 7.9 mm landing offset: a finger swept the box

Ruled out:
* **reach:** crouched fingertips are 0.7 cm above the floor, under the 4.0 cm box top;
* **timing:** the close started after the sequence's 0.5 s settle;
* **opening:** 90 mm around a 50 mm box, i.e. 16 mm clear on each side when centred, more than the 7.9 mm offset.

**Cause (replayed by FK):**
* The first body-shift sequence placed each leg at its target JOINTS while the other legs held the old height.
* In land -> crouch, the side legs' 4.2 cm body shifts run along the finger axis (y). They came AFTER the fingertips
  were already below the box top (3.8 cm), so the open finger swept **26 mm** into the box.
* The box ended about 1.5002 m from home (spawned at 1.5 m). That fits a ~2.4 cm sideways push; it is consistent with
  this cause but not proof, because the box pose was not logged.
* The same replay showed a second flaw: placed crouch feet hung above the floor while two legs carried the body.

**Fix:**
* Each foot is re-placed at its target x, y **at the higher body height**.
* The body height then changes in 4 IK steps with **all feet planted**: raise first, lower last.
* Every body shift now happens with the fingertips above the object: minimum finger-box clearance **16 mm** (test).
  Planted feet never move in the world (test), and never two feet up (test).

Also fixed: the reported 5.0 N "grip force" with nothing gripped was the finger controller's drive effort while
moving. The force estimate is now 0 unless the finger is stalled (test).

## 3. Touchdown 0.303 m/s and tilt 14.7 deg: not the 100 g or the gains; very likely the springy legs (unproven)

Same retest, same 1476 g, same gains:

| run | legs | touchdown | tilt |
|---|---|---|---|
| first_flight, Gazebo | rigid | 0.154 m/s | 1.9 deg |
| mode_switch, Gazebo | rigid | 0.174 / 0.187 m/s | 12.1 / 12.2 deg |
| claw, offline | rigid | 0.131 m/s | 12.6 deg |
| **claw, Gazebo** | **joint position control (P 60, d 0.5)** | **0.303** | **14.7** |

* The extra 100 g added about 0.01-0.02 m/s in the rigid runs (first_flight was 0.143 at 1376 g), and the gains pass
  offline at the new mass. So they are not the cause.
* **Hypothesis for the touchdown** (not proven without a trace): the old contact estimate also needed |vz| < 0.1 m/s.
  With springy, lightly damped legs the body bounces after touchdown, so it kept reading "airborne" and the recorder
  took the bounce velocity as the touchdown speed. The FK contact estimate (height only, per foot) latches at the
  first real contact.
* **Hypothesis for the tilt** (within the 20 deg limit): the hanging P-controlled legs swing during the 2 m/s^2
  accelerations and shift the CoM.

## Proposed next run

* Re-run `scripts/gazebo_retest.sh` with these fixes. Every mission run now writes `trace_*.csv` (per sample: mode,
  pose, per-foot heights, all joints, claw state / opening / force / finger speed, box pose, sequence phase), so
  items 2 and 3 can be confirmed or rejected from data.
* Do not change the leg damping before the trace shows a bounce.
* Thresholds unchanged.
