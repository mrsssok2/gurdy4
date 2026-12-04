# Drone VLA held-out eval: vla_grasp_heldout_v1 (SPENT)

Suite: `ros2_ws/src/gurdy4_modes/config/vla_grasp_heldout_v1.yaml` (independent author, commit 174244d, sha256 c3294abf...,
30 cases; never opened by the assistant). Frozen eval checkout `../gurdy4-vlaeval` at 102d8c4, run
`results/vla_eval/20261204_104041` (2026-12-04 10:40-14:22 UTC, under the GPU lock): dev smoke PASS, then 30 cases x
scripted + VLA x 3 runs = 180 episodes, one fresh Gazebo stack each, 0 errors. Rule: `docs/vla_plan.md` (fixed before the run).
**The suite is now spent** (regression only).

| controller | successes / 90 | per run (mean, range) | dropped | knocked over (as graded) | false "secured" | errors |
|---|---|---|---|---|---|---|
| scripted | 52 | 16 / 18 / 18 (17.3, 16-18) | 0 | 3 | 0 | 0 |
| VLA (SmolVLA, 12k steps) | **77** | 25 / 27 / 25 (25.7, 25-27) | 0 | **19** | 0 | 0 |

VLA control: the loop runs at 10 Hz (sim time); policy /act latency over 1980 calls p50 12.9 ms, p95 33.5 ms (rule: p95 <=
100 ms: met); 22 calls and 2.4 body shifts per try on average.

## Verdict by the pre-registered rule

complete yes, success not lower yes (77 vs 52), dropped yes, false secured yes, 10 Hz yes, **knocked over not higher: NO
(19 vs 3)** -> **SCRIPTED GRASP STAYS**. The end-to-end claw mission criterion was not run, so the VLA could at most have
been a candidate.

**Grader caveat (INC-2026-12-04-03):** the brief defines knocked over as "box tilted > 30 deg or moved > 3 cm BEFORE the
close"; the grader (`vla_grasp.run_case`) took the box attitude AFTER the lift. 14 of the VLA's 19 knock-overs are
successful grasps whose box hangs tilted > 30 deg in the claw after the lift (the old pivot-about-the-pads mode the palm
stop fixed for the square scripted grasp); the per-try log keeps only the boolean, so the pre-close count cannot be
recomputed. The verdict above is the one the committed rule code produced; it is not re-scored. A tilted held box is a
real quality problem either way (it is how boxes were lost in held-out v3).

## Failures by cause

**Scripted (38 of 90)**
* 28: the re-centre refused a body shift beyond the hip-yaw limit (+-0.60 rad). The held-out cases go up to +-8 deg yaw
  and 20 mm offset, past the teacher's envelope (INC-2026-12-03-13: the teacher squares the body with every foot planted).
* 8: the re-centre ended > 3 mm / 1 deg off after its shift budget and failed rather than closing on a guess (by design,
  INC-2026-11-30-03).
* 2: after the grasp, the "legs land" sequence was infeasible (a leg-0 shift needs hip yaw beyond its limit; the
  INC-2026-11-29-03 family).

**VLA (13 of 90)**
* 4: timeout (40 s) without completing the grasp; 4: the object was lost from the claw after the close; 3: closed on
  nothing (gripped while off the box); 2: a policy shift refused at the hip-yaw limit (the primitive's joint-limit check
  held). Root cause per failure NOT determined: the eval writes no per-tick trace (partial; not recorded as incidents).
* Why the VLA succeeds more often: it closes the claw without the scripted 3 mm / 1 deg re-centre gate and makes small
  shifts (2.4 per try), so it grasps boxes the scripted controller refuses; the price is more tilted boxes in the claw.

## Next (not done)
Per-tick traces in the eval, a pre-close knock-over measure, a new held-out set, and an end-to-end mission criterion,
before any further VLA decision.
