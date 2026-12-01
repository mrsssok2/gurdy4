#!/usr/bin/env bash
# Gazebo VLN DEV run, ONE command: the VLN node (gurdy4_flight/vln_node.py; flags vln + flight_enabled + auto_mode_choice
# ON FOR THIS RUN ONLY) on the lab4_air world. Four commands are sent on /gurdy4/vln/command and graded from the replies
# and the robot state: two refusals that must not move the robot (altitude cap, person), "fly over the blue barrel and land
# near the red barrel", "go into the hallway". Scenario + thresholds: mission_tests.yaml vln_dev (committed before any run).
# Rigid legs + teleported walking (rule 5). Under the shared GPU lock (via lib_gz_test.sh); 1 dev run, not a held-out test.
#   scripts/vln_dev_run.sh   |   DRY=1 scripts/vln_dev_run.sh  (preflight + offline dry run on the numpy model, no Docker)
#   VLN_WORLD=empty scripts/vln_dev_run.sh   (the same commands + lab4_air map, Gazebo without walls: run this first)
#   NOT_BEFORE="2026-11-29 06:00 UTC" scripts/vln_dev_run.sh   (sleeps until then, then waits on the lock)
if [ -n "${NOT_BEFORE:-}" ] && [ "${DRY:-0}" != "1" ]; then
  T=$(date -u -d "$NOT_BEFORE" +%s); while [ "$(date -u +%s)" -lt "$T" ]; do sleep 60; done
fi
export GURDY4_RUN_FLAGS="vln flight_enabled auto_mode_choice"
export PY="${PY:-.venv/bin/python}"   # World3D needs scipy (the gurdy3 venv has none; the ROS image has scipy 1.11.4)
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main vln_dev_run vln
