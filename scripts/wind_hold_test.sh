#!/usr/bin/env bash
# Gazebo DEV run (1 run), ONE command: wind_hold in Gazebo (empty_wind + a persistent 1.0 N force; mission_tests.yaml wind_hold_dev).
# Scenario + thresholds committed before any run. Flags ON FOR THIS RUN ONLY: flight_enabled wind_hold.
# Under the shared GPU lock (via lib_gz_test.sh; a batch holding it does not wait again).
#   scripts/wind_hold_test.sh   |   DRY=1 scripts/wind_hold_test.sh  (preflight + offline dry run on the numpy model, no Docker)
export GURDY4_RUN_FLAGS="flight_enabled wind_hold"
export PY="${PY:-.venv/bin/python}"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main wind_hold_test wind
