# Grasp VLA plan (flag vla_grasp, off): belly-claw GRASP phase only

Flight, the land-over and every safety rule stay classical. The VLA (SmolVLA fine-tune, LeRobot 0.4.2) replaces only the
re-centre + lower to the palm + close + lift after the land-over.

## Data (2026-12-03, Gazebo, scripted claw = the teacher)
300 demos (seeds 1000-1299; |yaw| <= 5 deg, landing offset <= 15 mm, IK-feasible), 207 ground-truth successes selected
(188 train / 19 val). Pack `vla_grasp_v1_upload.tar` sha256 83ba568002faef9f09a0eb9e60714ef09b774c9f85acc1b539505c028dbfe21d.

## Held-out suite (committed alone before any training or evaluation)
`ros2_ws/src/gurdy4_modes/config/vla_grasp_heldout_v1.yaml`, commit 174244d (independent author),
**sha256 c3294abf78048743f22f570580cf5ccb0faff3618645caed40472a3d7524b688**. Loader check 2026-12-04: OK (30 cases). Not
opened by the assistant. Every eval checks this sha256 before it runs (EXPECT_SHA) and refuses on a mismatch.

## Decision rule (fixed before any VLA run)
Both controllers (scripted grasp, VLA) run every case on the same commit, 3 runs at the end (mean, range, failures with
root causes). The VLA replaces the scripted grasp only if ALL hold: successes not lower; knocked-over, dropped and false
"secured" claims not higher; >= 10 Hz on the laptop RTX 4050 within the VRAM budget; the claw mission end to end not worse.
Otherwise the scripted grasp stays (and that is recorded as the result).
