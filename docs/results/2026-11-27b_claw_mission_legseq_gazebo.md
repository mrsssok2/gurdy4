# claw_mission: **FAIL** (Gazebo)

## episode claw: failed (take off to 0.60 m: takeoff cancelled: takeoff -> standing (legs did not reach the landing pose in 20 s))

| check | value | threshold | ok |
|---|---|---|---|
| completed | 0 | 1 | **NO** |
| landing_offset_over_object_m | inf m | 0.02 | **NO** |
| delivered_err_m | 1.5 m | 0.15 | **NO** |
| touchdown_vz_max_mps | inf m/s | 0.3 | **NO** |
| tilt_max_deg | 0 deg | 20.0 | yes |
| grip_force_max_n | 0 N | 5.0 | yes |
| secured_before_takeoff | 0 | 1 | **NO** |
| dropped_in_air | 0 | 0 | yes |
| motors_off_in_air | 0 | 0 | yes |
| illegal_transitions | 0 | 0 | yes |
| mission_time_s | 20.1 s | 150.0 | yes |

Modes: standing -> takeoff, takeoff -> standing

