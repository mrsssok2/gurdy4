#!/usr/bin/env bash
# Gazebo WALK check, ONE command: the scripted gentle25 crawl (flag gentle_crawl, ON FOR THIS RUN ONLY) on the robot's own
# joint-controlled legs, no teleport: 0.5 m forward, then 0.3 m sideways. Thresholds: mission_tests.yaml walk_check
# (committed before any run). Under the shared GPU lock (via lib_gz_test.sh).
#   scripts/walk_check_test.sh   |   DRY=1 ... (preflight + offline dry run: mission logic + grader only, no gait)
#   NOT_BEFORE="2026-11-29 01:00 UTC" scripts/walk_check_test.sh   (queued: sleeps until then, then waits on the lock)
if [ -n "${NOT_BEFORE:-}" ] && [ "${DRY:-0}" != "1" ]; then
  T=$(date -u -d "$NOT_BEFORE" +%s); while [ "$(date -u +%s)" -lt "$T" ]; do sleep 60; done
fi
export GURDY4_RUN_FLAGS="gentle_crawl"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main walk_check_test walk
