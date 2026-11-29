#!/usr/bin/env bash
# Gazebo belly-claw mission, ONE command (NOT RUN YET): fly to a 50 mm / 80 g box -> land over it -> crouch -> grab
# (force-limited, "secured") -> legs to the landing pose -> take off -> fly back -> land -> release.
# Leg + finger joints on gz JointPositionController (joint_ctrl:=true); grasp = friction (no attach plugin).
# Thresholds: ros2_ws/src/gurdy4_modes/config/mission_tests.yaml (claw_mission). Runbook: docs/mission_tests_runbook.md
#   scripts/claw_mission_test.sh  |   DRY=1 ...   |   FORCE=1 ...
# Flag leg_step_sequence ON for this run only (config/flags.yaml stays all-off): ground pose changes one leg at a time.
# claw_coupled: fingers coupled like the real one-servo rack (also switches the launch to claw_coupled:=true).
# claw_recentre: re-centre over the box after the crouch (the crouch drifts the body 1-3 cm).
# CLAW_PALM_STOP=1: + flag claw_palm_stop (36 mm fingers + the lower crouch, launch claw_palm_stop:=true), this run only.
export GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre${CLAW_PALM_STOP:+ claw_palm_stop}"
source "$(dirname "$0")/lib_gz_test.sh"
gz_test_main claw_mission_test claw
