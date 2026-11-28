#!/usr/bin/env bash
# Gazebo claw mission with the BELLY CAMERA (flag belly_camera, on for this run only): the box pose for land-over,
# recentre and "object seen" comes from gurdy4_walk/box_vision.py on /gurdy4/down_camera; the Gazebo box pose is used
# only by the grader. Same scenario + thresholds as claw_mission (mission_tests.yaml), plus the claw flags of
# claw_mission_test.sh. scripts/claw_mission_test.sh and heldout_claw_v2.sh are NOT changed.
#   scripts/claw_vision_test.sh   |   DRY=1 ... (offline dry run: rendered frames, NOT Gazebo)
#   NOT_BEFORE="2026-11-29 03:00 UTC" scripts/claw_vision_test.sh   (queued; then waits on the GPU lock)
if [ -n "${NOT_BEFORE:-}" ] && [ "${DRY:-0}" != "1" ]; then
  T=$(date -u -d "$NOT_BEFORE" +%s); while [ "$(date -u +%s)" -lt "$T" ]; do sleep 60; done
fi
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre belly_camera"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main claw_vision_test claw
