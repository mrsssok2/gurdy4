#!/usr/bin/env bash
# Gazebo BRAIN end-to-end DEV run, ONE command: voice text -> router -> flight agent (flag brain_flight, this run only) +
# the unchanged Gurdy 3.0 agent -> the claw fetch on lab4_air_fetch (joint legs, coupled claw, re-centre, palm stop).
# Scenario + thresholds: mission_tests.yaml brain_e2e_dev (committed before any run). Keyword parsing (no LLM next to
# Gazebo). Under the shared GPU lock (lib_gz_test.sh). 1 dev run, not a held-out test.
#   scripts/brain_e2e_dev_run.sh   |   DRY=1 scripts/brain_e2e_dev_run.sh  (offline dry run on the numpy model, no Docker)
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre brain_flight vln auto_mode_choice"
export PY="${PY:-.venv/bin/python}"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main brain_e2e_dev_run brain
