# Website on the real Gazebo robot: dev check (1 run, 2026-12-05, under the GPU lock)

`scripts/web_robot_check.sh` -> `scripts/start_web_robot.sh` (flags web_ui + web_gazebo for this run; lab4_air_fetch, claw
set-up, ROS 2 stack) and the commands sent through the website's HTTP API (`gurdy4_web/check.py`). Results
`results/web_robot_check/20261205_054050` (check.json: checks, chat, 71 state samples). Text only (no voice, no camera).

| step | result |
|---|---|
| "fly to the blue barrel" + "yes" | PASS: flew at 0.6 m (peak z 0.628 m) and landed 0.60 m from the barrel, as designed ("Done: the flight to the blue barrel") |
| "land" (on the ground) | PASS: "I'm on the ground already.", nothing moved |
| "take off" | PASS: z 0.61 m, flying |
| E-STOP in the air | PASS: "Stopping: emergency landing now." -> emergency_land -> standing at z 0.0 |

Before this PASS: two root causes fixed first, INC-2026-12-05-01 (WaitStable vs the leg sequence: a takeoff right after a
landing failed) and INC-2026-12-05-02 (the website crashed in the container: PYTHONPATH replaced, rclpy lost; the run
printed PASS). Not run: voice and the camera panel in Gazebo (the voice path was checked on the offline robot,
2026-12-04b).
