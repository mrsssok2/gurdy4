# mode_switch: **PASS** (Gazebo)

## episode route: done

| check | value | threshold | ok |
|---|---|---|---|
| completed | 1 | 1 | yes |
| decisions_match | 1 | 1 | yes |
| modes_match | 1 | 1 | yes |
| final_pos_err_m | 0 m | 0.15 | yes |
| landing_offset_m | 0.0116 m | 0.15 | yes |
| touchdown_vz_max_mps | 0.1541 m/s | 0.3 | yes |
| tilt_max_deg | 12.2035 deg | 20.0 | yes |
| mission_time_s | 11.3 s | 150.0 | yes |
| battery_used_pct | 1.7997 % | 15.0 | yes |
| motors_off_in_air | 0 | 0 | yes |
| illegal_transitions | 0 | 0 | yes |

Modes: standing -> walking, walking -> standing, standing -> takeoff, takeoff -> flying, flying -> landing, landing -> standing, standing -> walking, walking -> standing

## episode abort: aborted (test abort in the air)

| check | value | threshold | ok |
|---|---|---|---|
| aborted | 1 | 1 | yes |
| emergency_descent | 1 | 1 | yes |
| landed_and_disarmed | 1 | 1 | yes |
| touchdown_vz_max_mps | 0.1836 m/s | 0.3 | yes |
| tilt_max_deg | 12.166 deg | 20.0 | yes |
| motors_off_in_air | 0 | 0 | yes |
| illegal_transitions | 0 | 0 | yes |

Modes: standing -> takeoff, takeoff -> flying, flying -> emergency_land, emergency_land -> standing

