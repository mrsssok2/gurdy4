# 2026-11-30 Gazebo: re-centre fix (INC-2026-11-30-03) claw dev run + held-out v6 x3

Chain `chain_b_v6.sh` under `~/projects/.gpu_lock` (one hold, 17:26-17:43 UTC) after 10 min of a free lock with no gurdy3
container. Default flags: `claw_palm_stop` and `vi_desaturate` ON (user decision 2026-11-30), **`sim_dt` OFF**. Every
summary lists run_flags `claw_coupled, claw_palm_stop, claw_recentre, leg_step_sequence, vi_desaturate`. Held-out v6
committed before any run (b838533); thresholds unchanged; nothing tuned.

**Offline suite:** the first chain (17:06) stopped before Gazebo on 1 failure: a second default-flags test
(`test_manager.py::test_flags_file_is_default_off`) still expected only claw_palm_stop on. Fixed (0f8e702); then 614
passed, 1 skipped.

## Dev run (results/claw_mission_test/20261130_173614): PASS
Landing over the box 2.8 mm, delivered 2.9 mm, touchdown 0.203 m/s, 64.2 s.

## Held-out v6 x3 (box (2.0, 1.8), home (-0.8, -1.2)): **3/3 PASS**
| metric | mean | range |
|---|---|---|
| landing over the box | 2.3 mm | 0.4-4.1 |
| delivered error | 5.3 mm | 3.3-7.1 |
| touchdown (limit 0.3) | 0.171 m/s | 0.169-0.175 |
| tilt max (limit 20) | 11.9 deg | 11.6-12.3 |
| mission time (limit 150) | 63.6 s | 62.5-64.9 |
| re-centre end offset | 2.5 mm | 2.3-2.5 (all within the 3 mm tolerance) |
| offset along the pads at the close (pre-close limit 10 mm) | 1.4 mm | 0.3-2.3 |
Failures: none. Dropped in air 0 in all runs.

## The fix in Gazebo
* The re-centre ended within tolerance every time: 0.45-1.65 s.
* Try 3's crouch left the body **-6.7 deg** off square, close to v5 try 1's -8.7. It squared up to -0.8 deg with the
  claw 2.5 mm from the box, then closed 0.3 mm off along the pads.
* The pre-close check ran in all 4 runs and passed each time; it never had to refuse.
* After the close, on the ground (close -> stable stance), the box pitched at most 2.2-2.6 deg (v5 try 1: 13.2).
  Sink was 0.4-1.4 mm, but **5.6 mm in v6 try 3** at only 2.6 deg of pitch. That try still delivered (7.1 mm); the
  sink is unexplained, a watch item.
* Box pitch 10-12 deg in flight was logged in every run, about the body's own tilt (11.6-12.3 deg). Not analysed
  further.
* A refusal (re-centre budget exhausted, or the pre-close check) was NOT exercised in Gazebo. It is shown only by the
  replay tests (`tests/test_recentre_budget.py`).
