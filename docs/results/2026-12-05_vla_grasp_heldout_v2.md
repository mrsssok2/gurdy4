# Drone VLA round 2: held-out v2 + the end-to-end claw mission (SPENT)

Suite `vla_grasp_heldout_v2.yaml` (independent author, ba18c18, sha256 1872b042...3b18, 30 cases; not opened by the
assistant). Frozen checkout `../gurdy4-vlaeval2` at a1a3b94; run `results/vla_eval/tonight_20261204_173023` (dev smoke 8/8 PASS)
and `results/vla_eval/20261204_174429` (2026-12-04 17:44-23:09 UTC, GPU lock): 30 cases x scripted + VLA x 3 grasp runs + 1
end-to-end claw mission each = 240 episodes, fresh Gazebo stack each, 0 errors. Grader with the fixed pre-close knock-over
measure (INC-2026-12-04-03). Rule: `docs/vla_plan.md` "Round 2" (written before the run). **The suite is now spent.**

## Grasp (3 runs x 30 cases)

| controller | successes / 90 | per run (mean, range) | knocked over (pre-close) | held tilted > 30 deg | dropped | false "secured" | errors |
|---|---|---|---|---|---|---|---|
| scripted | 57 | 17 / 20 / 20 (19.0, 17-20) | 0 | 0 | 0 | 0 | 0 |
| VLA | **85** | 29 / 28 / 28 (28.3, 28-29) | **3** | 3 | 0 | 0 | 0 |

VLA control: 10 Hz loop (sim time), policy /act p50 12.8 ms, p95 40.3 ms over 2730 calls (rule: p95 <= 100 ms, met); 22.8
calls per try.

## End-to-end claw mission (1 per case per controller)

| controller | successes / 30 | dropped in the air | delivered error (successes) |
|---|---|---|---|
| scripted | 20 | 0 | 0.1-8.8 mm |
| VLA | **28** | 0 | 0.1-23.7 mm |

## Verdict by the pre-registered rule

complete yes; grasp successes not lower yes (85 vs 57); **knocked over not higher: NO (3 vs 0)**; dropped yes; false secured
yes; 10 Hz yes; end-to-end successes not lower yes (28 vs 20); in-air drops yes -> **SCRIPTED GRASP STAYS** (one criterion
fails). Flag `vla_grasp` stays off.

## Failures by cause

**Scripted** (grasp 33, end-to-end 10), all refusals or faults with the reason, nothing knocked over or dropped:
* 25 + 7: the re-centre refused a shift beyond the hip-yaw limit (+-0.60 rad): the cases' yaw / offset (up to 8 deg / 20 mm)
  exceed the teacher's envelope (INC-2026-12-03-13);
* 3 + 3: the re-centre ended > 3 mm / 1 deg off after its budget and failed instead of closing (INC-2026-11-30-03 design);
* 4: "legs land" after the grasp was infeasible (a leg-0 shift needs hip yaw beyond the limit; INC-2026-11-29-03 family);
* 1: the object was lost from the claw during "legs land".

**VLA** (grasp 5, end-to-end 2):
* knock-overs: cases m24 (runs 2 and 3) and m20 (run 3, and its end-to-end try): the box was on its side (86-90 deg) and
  3.2-4.2 cm from its spot when the claw started closing, i.e. the robot pushed it over while shifting before the grasp.
  The same two cases account for 3 of the 4 grasp timeouts and the end-to-end leg fault. One knocked-over m24 try still
  counted as a success (the box was lifted on its side). Why the policy pushes these two placements over: root cause NOT
  found (the eval writes no per-tick trace; partial, not recorded as an incident);
* 4 grasp timeouts (40 s; 3 of them m20 / m24 as above), 1 object lost after the close; end-to-end: 1 timeout, 1 leg
  sequence fault (unshift timeout, knee_0 off) after the m20 box tipped;
* held tilted > 30 deg: 3 successful VLA grasps (one held upside down, 179.5 deg) -- reported, not a criterion.

## What this shows
The VLA grasps far more boxes than the scripted controller (85 vs 57; end to end 28 vs 20) because it does not stop at
the scripted 3 mm / 1 deg re-centre gate or the teacher's hip-yaw envelope, at 10 Hz well inside the latency budget. It
also knocked a box over on 2 of the 30 placements, which the pre-registered rule does not allow. Next (not done): per-tick
traces of the knock-over cases, then a fix and a new held-out set.
