#!/usr/bin/env bash
# Gazebo walk <-> fly switching test, ONE command (NOT RUN YET):
#   episode 1: walk 1 m -> fly 3 m over a "trench" -> walk 1 m (decided per leg by the energy-aware decision);
#   episode 2 (after a teleport reset): the flight is aborted mid-air -> emergency descent, never a motor cut.
# Rigid land-pose legs (no leg controllers yet); walking legs are teleports (no gait yet: stage S4).
# Thresholds: ros2_ws/src/gurdy4_modes/config/mission_tests.yaml (mode_switch). Runbook: docs/mission_tests_runbook.md
#   scripts/mode_switch_test.sh   |   DRY=1 ... (preflight + offline dry run)   |   FORCE=1 ... (skip busy checks)
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main mode_switch_test mode_switch
