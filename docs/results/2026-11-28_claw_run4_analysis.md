# Claw run 2026-11-27 14:25 (4th Gazebo attempt): fresh-eyes analysis (CPU only)

Run: `results/claw_mission_test/20261127_142550` (the first run with a per-sample trace; excerpt committed as
`tests/data/claw_run_20261127_142550_close.csv`). Reported failure: "legs land: object lost from the claw".

## Timeline (from the trace)

| time (s) | what happened |
|---|---|
| 14.5 | landed over the box: robot x 1.4912, box 1.5000 (8.9 mm off), 4 feet down, touchdown 0.197 m/s |
| 14.5-20.5 | 4 leg re-placements, one foot up at a time (16-18 mm lift), body shifts of 3-4 cm at land height; box untouched (z 0.0200) |
| 20.5-21.75 | body lowered 0.164 -> 0.116 m in 4 steps, all feet planted; box untouched |
| 22.30 | close commanded; fingers travel at 0.10 m/s each |
| 22.55 | fingers touch the box and centre it (box y +4.3 mm); stall at 52.0 mm opening (box 50 mm) |
| 22.60-22.85 | stalled, 5.0 N, box seen -> **secured** (0.3 s hold) |
| 23.05-23.10 | body rises 0.116 -> 0.131 m; **the box rises with it, z 0.020 -> 0.033 m**: the friction grip holds |
| 23.10 | finger_r moves 0.4 mm in one 50 ms sample -> force estimate 0 N -> claw "lost" -> mission failed |

## Root cause: a false "lost" from the force estimate (my previous fix), not a failed grasp

* After run 3, the squeeze estimate was made valid only while the fingers are "stalled": speed < 2 mm/s, from ONE
  50 ms sample.
* When the legs started lifting the body, the gripped box settled and one finger moved 0.4 mm (6.4 mm/s). The estimate
  read 0 N for that sample.
* The slip rule said: force < 1 N -> lost, immediately.
* The opening changed 52.1 -> 51.8 mm (slip limit 4 mm). The box was 13 mm off the floor in the claw.
* A second false reading in the same trace: 5.0 N on the first closing sample (22.35 s). The fingers were commanded
  but not yet moving, so they looked "stalled" with a large position error.

## Earlier assumptions, checked against this trace

| assumption | verdict |
|---|---|
| box size / pose (50 x 50 x 40 mm at 1.5, 0, z 0.02) | confirmed (box_z 0.0200 until gripped) |
| landing accuracy good enough for the claw (+-20 mm) | confirmed: 8.9 mm in x (along the fingers' width), 4 mm in y; the fingers centred the box |
| crouch reach (fingertips 0.7 cm above the floor) | confirmed: base 0.116 m, the fingers closed on the box sides |
| finger sweep during the crouch (run 3 cause) | fixed: box untouched through the whole sequence |
| one foot up at a time, knees strong enough (X15-1809) | confirmed: feet heights 0 / 17 mm, every phase 0.30 s, no fault |
| friction grasp can lift the box (5 N per finger, mu 1) | confirmed for a 13 mm lift; flight not reached yet |
| grader: motors_off_in_air | 0 in this run (FK feet heights) |
| touchdown 0.303 m/s in run 3 was a measurement artefact | consistent: 0.197 m/s here with the same legs and gains |

## Fix (smallest; tests first; thresholds unchanged)

1. `GzClawPlant.force()`: travel threshold 2 -> **20 mm/s**. Free closing is 100 mm/s; the settle was 6.4 mm/s. No
   force is reported for 0.15 s after a new finger target.
2. `Claw`: a low-force reading must persist `slip_confirm_s` = 0.15 s before "lost". A geometric slip (the opening
   shrinks by 4 mm, or closes fully) is still immediate.
3. Tests replay the measured finger joints of this run through the real plant + claw logic:
   * the grasp stays "holding";
   * no force is reported before contact;
   * a real drop (fingers closing on nothing) is still "lost" within 0.15 s.

## Not yet seen in Gazebo (next run)

The leg re-placement back to the landing pose while holding the box, the takeoff with 80 g, the flight with a
friction grip, the landing, and the release. One command: `scripts/claw_mission_test.sh`. It writes
`trace_claw.csv` again.
