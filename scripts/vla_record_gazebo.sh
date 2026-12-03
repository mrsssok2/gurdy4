#!/usr/bin/env bash
# Grasp VLA teacher demos in Gazebo (flag vla_grasp + the claw test's flags, THIS RUN ONLY): one session, VLA_N episodes
# from VLA_SEED0 (robot teleported + box set to the plan pose incl. yaw per episode; scripted claw = the teacher; only
# simulator ground-truth successes are selected later). Belly camera recorded (the teacher uses the box pose, not vision).
# Takes the shared GPU lock for the whole run (Gazebo).  NOT RUN as of 2026-12-03.
#   VLA_N=10 VLA_SEED0=0 scripts/vla_record_gazebo.sh      # dev check first (the smoke verdict: >= 8 episodes, >= 6 successes)
#   VLA_N=300 VLA_SEED0=1000 scripts/vla_record_gazebo.sh  # the demo set (about 1 min sim each: estimate)
#   DRY=1 scripts/vla_record_gazebo.sh                     # offline dry run only (2 episodes on the numpy robot), no lock
set -uo pipefail
cd "$(dirname "$0")/.."
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre vla_grasp"
export VLA_N="${VLA_N:-10}" VLA_SEED0="${VLA_SEED0:-0}"
source scripts/lib_gz_test.sh
gz_test_main vla_demos vla_demos
