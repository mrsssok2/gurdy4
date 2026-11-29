# 2026-11-29 night: palm-stop claw dev run + held-out claw v4 (Gazebo)

Code 8bbcff9 (palm stop + re-centre at a 6 mm palm gap + "lower to the palm" + yaw hold; INC-2026-11-29-11 / -12).
Flags per run: `leg_step_sequence claw_coupled claw_recentre claw_palm_stop` (+ pad contact sensors, logging only).
Thresholds: the committed dev claw block, unchanged. Held-out v4 committed in 0540e5e BEFORE any run, and before the
palm stop or its re-centre fix ever ran in Gazebo. Under `~/projects/.gpu_lock`; the dev run had to pass before v4.

## Dev run (box (1.5, 0.0)): PASS
`results/claw_mission_test/20261129_185357`: landing over the box 2.4 mm, delivered 5.1 mm, touchdown 0.238 m/s,
tilt 12.2 deg, 61.7 s. Re-centre: box 4.39 deg off square -> 0.24 deg, palm clear (4.7 -> 3.9 mm); "lower to the palm"
put the palm on the box top (0.0 mm in Gazebo; 2 mm in the model); closed at 50.3 mm on the 50 mm box, 0.84 deg off.

## Held-out v4 (box (-1.2, 1.6), home (1.3, 0.6)): **3 / 3 PASS** (`results/heldout_v4/`)

| try | landing over the box | delivered | touchdown | box off square: re-centre start -> close | box pitch | sink (down) | dir |
|---|---|---|---|---|---|---|---|
| 1 | 2.2 mm | 2.3 mm | 0.236 m/s | -2.69 -> -1.90 deg | -2.3..+1.1 deg | 0 mm | `20261129_185550` |
| 2 | 5.5 mm | 2.3 mm | 0.287 m/s | -0.01 -> -0.00 deg | -1.5..+4.4 deg | 2 mm | `20261129_185741` |
| 3 | 0.5 mm | 1.6 mm | 0.285 m/s | +4.96 -> -1.43 deg | -1.1..+2.5 deg | 1 mm | `20261129_185923` |

Mean (range): landing 2.7 mm (0.5-5.5), delivered 2.1 mm (1.6-2.3), touchdown 0.269 m/s (0.236-0.287), mission
64.5 s (64.0-64.9). Failures: none. Summaries now say `"heldout": "heldout_v4"`.

## The box in the claw, before vs after (pad contact sensors)

| | held-out v3 / dev runs, normal crouch | palm stop (dev + v4, 4 runs) |
|---|---|---|
| contact points per pad | 1-2 (often 1, at the finger tip) | **4** (20 x 36 mm) from the leg moves on |
| squeeze per pad (median) | 4.44 N | 4.44 N (brief min 2.4-3.8 N) |
| box pitch while held | +-30..86 deg | -2.3..+4.4 deg |
| fast tipping events (> 100 deg/s) | up to 14 per run | **0** |
| sink through the pads | 10-34 mm (lost at 130 mm) | <= 2 mm |

Upward moves of the box of up to 7 mm relative to the body appear in some runs (the box's offset reached -63 mm from
-70); not checked against the timeline (probably the landing at home with the box touching the floor first).

## Limits / not shown
* The palm-stop crouch is set for the 40 mm box only; any other height is now refused (below). The VLN fetch box and
  the camera-guided claw mission with the palm stop are NOT RUN in Gazebo (their offline dry runs pass).
* "Lower to the palm" ended with the palm ON the box top in Gazebo (body 1.4-2.0 mm lower than the model): harmless
  here (no leg move before the close), not designed for.
* Pad tangential (z) forces remain unusable at point contacts (INC-2026-11-29-11).
* **Watch item (open, CPU analysis tomorrow, no threshold change): touchdown 0.287 / 0.285 m/s in two v4 tries
  against the 0.3 m/s limit** (0.236-0.294 in today's claw runs; the margin is 4-5 %).

## After the result (user decision): `claw_palm_stop` ON by default
The one documented rule-2 exception (`tests/test_repo.py` DEFAULT_ON, `config/flags.yaml`). Guard: the mission's first
step (`missions.PalmStopCheck`) refuses the palm-stop grasp, before anything moves, when the object's height is not
40 mm (+-1 mm) or unknown, with the reason ("palm stop is set for a 40 mm tall object; X is 50 mm: refusing the
palm-stop grasp (that height needs its own crouch)"). Heights come from the mission object spec and, for VLN fetches,
from the world's object top. `mission_inside.sh` and `view_claw_mission.sh` now follow the effective flag, so the
Gazebo fingers always match the logic. A step that refused in its `start()` as the FIRST step used to escape the mission
executor (latent bug): now it fails the mission like any other step.
