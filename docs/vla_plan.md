# Grasp VLA plan (flag vla_grasp, off): belly-claw GRASP phase only

Flight, the land-over and every safety rule stay classical. The VLA (SmolVLA fine-tune, LeRobot 0.4.2) replaces only the
re-centre + lower to the palm + close + lift after the land-over.

## Data (2026-12-03, Gazebo, scripted claw = the teacher)
300 demos (seeds 1000-1299; |yaw| <= 5 deg, landing offset <= 15 mm, IK-feasible), 207 ground-truth successes selected
(188 train / 19 val). Pack `vla_grasp_v1_upload.tar` sha256 83ba568002faef9f09a0eb9e60714ef09b774c9f85acc1b539505c028dbfe21d.

## Held-out suite (committed alone before any training or evaluation) -- SPENT 2026-12-04
Scored once (results/vla_eval/20261204_104041, docs/results/2026-12-04_vla_grasp_heldout_v1.md): scripted 52/90, VLA 77/90,
knocked over 3 vs 19 (graded after the lift, INC-2026-12-04-03) -> scripted grasp stays. Regression only from now on.

`ros2_ws/src/gurdy4_modes/config/vla_grasp_heldout_v1.yaml`, commit 174244d (independent author),
**sha256 c3294abf78048743f22f570580cf5ccb0faff3618645caed40472a3d7524b688**. Loader check 2026-12-04: OK (30 cases). Not
opened by the assistant. Every eval checks this sha256 before it runs (EXPECT_SHA) and refuses on a mismatch.

## Training (2026-12-04, Vast RTX 4090)
SmolVLA fine-tune of lerobot/smolvla_base, 12 000 steps, batch 64, final loss 0.007 (after INC-2026-12-04-01: NaN state
column). Results tar sha256 3e1abaa1243fdcbc2fd50661c9f439140b0e1ca8d8836c1e5b9571329a927452, unpacked to
models/vla/vla_grasp_v1 (git-ignored). CPU inference check on train frames: 5 finite actions (after INC-2026-12-04-02).

## Eval procedure (fixed 2026-12-04 before any eval run; `scripts/vla_eval_tonight.sh`)
1. Dev smoke: the 2 dev cases (`vla_grasp_dev.yaml`, not held-out) x both controllers x 1 run. Pass = 4 tries, 0 errors,
   every VLA try made >= 1 policy call. Otherwise STOP: held-out NOT RUN.
2. Held-out: 30 cases x scripted + VLA x 3 runs = 180 episodes, one fresh Gazebo stack each, the order alternating which
   controller goes first per case. Same commit, same flags (leg_step_sequence, claw_coupled, claw_recentre, vla_grasp +
   the defaults). The VLA acts only through the robot's own shift / close / lift primitives (joint limits and the claw's
   force / slip logic unchanged); the palm lower before the close is the teacher's fixed motion (not in the action space).
3. Report per controller: successes (total + per run: mean, range), knocked over, dropped, false "secured", errors; VLA
   /act latency p50 / p95.

## Decision rule (fixed before any VLA run)
Both controllers (scripted grasp, VLA) run every case on the same commit, 3 runs at the end (mean, range, failures with
root causes). The VLA replaces the scripted grasp only if ALL hold: successes not lower; knocked-over, dropped and false
"secured" claims not higher; >= 10 Hz on the laptop RTX 4050 within the VRAM budget; the claw mission end to end not worse.
Otherwise the scripted grasp stays (and that is recorded as the result).
Precisely (scripts/vla_eval.py verdict(); totals over the 3 runs): complete (90 tries per controller), VLA successes >=
scripted, knocked over / dropped / false secured each <= scripted, VLA /act p95 <= 100 ms (10 Hz). The end-to-end claw
mission criterion is NOT part of tonight's run: if every grasp check passes, the verdict is "candidate only" and the
scripted grasp stays until an end-to-end run passes too. An incomplete run (deadline / disk) gives no verdict.
