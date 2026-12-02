#!/usr/bin/env bash
# Gazebo DEV run (1 run), ONE command: landing -> hover abort (flag landing_abort_hover; mission_tests.yaml landing_abort_hover_dev).
# Scenario + thresholds committed before any run. Flags ON FOR THIS RUN ONLY: flight_enabled brain_flight vln brain_air_person_guard landing_abort_hover.
# Under the shared GPU lock (via lib_gz_test.sh; a batch holding it does not wait again).
#   scripts/landing_abort_test.sh   |   DRY=1 scripts/landing_abort_test.sh  (preflight + offline dry run on the numpy model, no Docker)
export GURDY4_RUN_FLAGS="flight_enabled brain_flight vln brain_air_person_guard landing_abort_hover"
export PY="${PY:-.venv/bin/python}"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main landing_abort_test landing_abort
