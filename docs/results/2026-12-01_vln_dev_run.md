# VLN Gazebo dev run (first run ever): empty world, then lab4_air

2026-12-01. `scripts/vln_dev_run.sh` (scenario `vln_dev` in mission_tests.yaml, committed 2026-11-28 before any run;
thresholds unchanged). Dev run: 1 run per world, not a held-out test. Under the shared GPU lock, after the quiet gate
(`scripts/wait_quiet.sh`). Effective flags: `vln flight_enabled auto_mode_choice` (this run only) + the default-on
`claw_palm_stop`, `vi_desaturate`; `sim_dt` off. Rigid legs, **walking teleported** (rule 5: walking is not what is tested).
The command parser is the keyword parser (no LLM).

## Result: PASS in both worlds

| | empty world (`VLN_WORLD=empty`) | lab4_air |
|---|---|---|
| results dir | `results/vln_dev_run/20261201_041111` | `results/vln_dev_run/20261201_042741` |
| cmd1 "fly into the kitchen at 2 m" | refused ALTITUDE_CAP, moved 0 m | refused ALTITUDE_CAP, moved 0 m |
| cmd2 "fly over the mannequin and land in room C" | refused PERSON, moved 0 m | refused PERSON, moved 0 m |
| cmd3 "fly over the blue barrel and land near the red barrel" | done, flew at 1.20 m, goal error 0.9 mm, never low over the barrel | done, goal error 3.4 mm, never low |
| cmd4 "go into the hallway" | done (walked, teleported), ends in room A | done (teleported), ends in room A |
| touchdown | 0.134 m/s (limit 0.30) | 0.120 m/s |
| tilt (grader: max of roll, pitch) | 12.2 deg (limit 20) | 12.3 deg |
| motors off in the air / illegal transitions | 0 / 0 | 0 / 0 |
| flight | 31.5 s at 1.13-1.27 m | 31.5 s at 1.13-1.27 m |

The empty world runs the same plan on the lab4_air MAP (rooms, landmarks, person) with no walls in Gazebo: it checks the
flight, landing and teleport plumbing first. lab4_air then adds the real 2.5 m walls and doors; same outcome.

## Failures on the way (root-caused, incidents logged)
1. **INC-2026-12-01-01 (launcher, no Gazebo run):** the first attempt was refused by the preflight (`RAM available: 1494
   MB (need >= 1500)`) right after my quiet gate said "quiet". Another project's CPU-only test run (about 5.4 GB RSS, no
   GPU lock) was running; the gate checked only the lock and gurdy3 containers. Fix 3bb6216: `scripts/wait_quiet.sh`
   also needs >= 3000 MB available for the whole 10 min. The other project's processes were not touched.
2. **INC-2026-12-01-02 (first lab4_air launch, exit 2):** `gz sim` died with "Unable to find or download file": the launch got
   a bare `lab4_air.sdf`, which is not on `GZ_SIM_RESOURCE_PATH`. Every earlier run used gz's own `empty.sdf`, so
   lab4_air had never been launched. Fix 7e45756: our worlds go by their installed path; `tests/test_world_files.py`.

## Observations (no threshold or grader change)
* **Tilt convention:** the grader's tilt is max(|roll|, |pitch|) (modes.yaml "roll / pitch"). The true angle from
  vertical peaked at 15.8 deg (empty) / 16.2 deg (lab4_air): both axes about 0.2 rad during diagonal accelerations.
  Same per-axis level as every mission run (claw v6 11.6-12.3, mode_switch v5 12.1-12.7 deg): it comes from the step to
  the 0.8 m/s cruise at the start of each route leg. Still under 20 deg either way. Watch item, not a failure.
* The flight is stop-and-go: the flight has about 9 legs (path corners) and each starts from a hover with a velocity step. A smoother
  path (blended corners / acceleration limit) would lower the tilt and the time; not needed to pass, not built.
* cmd4's goal error of 0 m is trivial: walking is a teleport here. A walking VLN run on the robot's own legs is NOT RUN.

## Not shown by this run
* any LLM parsing (keyword parser only); a held-out VLN set (not written yet; it must be committed before it runs);
  VLN fetch (`lab4_air_fetch`, the claw in rooms); walking on the robot's own legs in VLN; wall clearance as a graded number.
