# Claw run 2026-11-28 04:12 (7th Gazebo attempt): only "legs stand" failed (CPU analysis)

Run `results/claw_mission_test/20261128_041201`.
* **What worked, end to end:** grab, takeoff with the box, flight, landing at home; delivered 2.7 mm from home, no
  drop, no motors off in the air.
* **Failed:** the last step, "legs stand: timeout 21 s" (sequence fault: "leg 0: shift: timeout, knee_0 off by
  0.289 rad").

## What the trace shows

| time (s) | what happened |
|---|---|
| 47.60 | landed at home: 4 feet down, land pose |
| 47.65 | the manager's touchdown handler commands "stand" -> stand sequence #1 starts (leg 0: shift) |
| 48.00 | sequence #1 reaches "leg 0: lift" on schedule (leg 0's foot 18 mm up) |
| 48.10 | the mission's own "legs stand" step (after the release) asks for "stand" AGAIN -> the backend re-plans sequence #2 from the CURRENT state: leg 0 lifted, body shifted (hip yaws -0.385 / +0.379) |
| 48.10-69.15 | sequence #2 commands targets outside the joint limits; the joints sit at their LIMITS: knee_0 -1.20 (lower limit), hip_yaw_1 -0.60, hip_yaw_3 +0.60 (limits) -> timeout |

Rebuilt offline from the measured joints:
* sequence #1, from the real landing stance (47.60): 24 phases, **every target inside the joint limits**; it runs to
  the stand pose;
* sequence #2, from the mid-sequence state (48.10): **52 targets outside the joint limits**, e.g. knee_0 -1.489 rad
  (limit -1.2), hip yaw +-0.686 / 0.679 (limit 0.6).

## Verdict

* **Not torque-limited.** Sequence #1 moved on schedule (0.35 s per phase). The stuck joints were at their POSITION
  limits, not their effort limits. The 0.289 rad "error" is the target lying beyond the joint's travel. The hip-pitch
  open risk (1.35x, leg lifted) did not show here.
* **Not a timeout too short for 20 steps.** Sequence #2 could never converge.
* **Root cause:** a second request for the same pose restarted the sequence from a mid-phase state, and the planner
  accepted a plan beyond the joint limits.

## Fix (tests first; no threshold changed)

1. `set_leg_pose(name)` while a sequence to the same pose is running: no restart (Gazebo and offline backends).
2. `LegSequence` checks every planned target against the URDF joint limits. An infeasible plan faults at once with the
   joint, the value and the limit, and holds the start pose (never commands unreachable targets).
3. The mission's legs step fails at once with that fault reason (no 21 s timeout).
4. Tests replay `tests/data/claw_run_20261128_041201_stand.csv`:
   * the 48.10 re-plan is rejected as infeasible;
   * the 47.60 plan is feasible and reaches stand;
   * a second "stand" request mid-sequence keeps the running sequence (both backends);
   * the mission step fails with the reason.
