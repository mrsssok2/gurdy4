#!/usr/bin/env bash
# Gazebo DEV run (1 run), ONE command: VLN fetch through the VLN node (mission_tests.yaml vln_fetch_dev).
# Scenario + thresholds committed before any run. Flags ON FOR THIS RUN ONLY: vln flight_enabled auto_mode_choice leg_step_sequence claw_coupled claw_recentre.
# Under the shared GPU lock (via lib_gz_test.sh; a batch holding it does not wait again).
#   scripts/vln_fetch_test.sh   |   DRY=1 scripts/vln_fetch_test.sh  (preflight + offline dry run on the numpy model, no Docker)
export GURDY4_RUN_FLAGS="vln flight_enabled auto_mode_choice leg_step_sequence claw_coupled claw_recentre"
export PY="${PY:-.venv/bin/python}"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main vln_fetch_test vln_fetch
