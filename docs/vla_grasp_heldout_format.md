# Grasp VLA held-out suite (Gurdy 4.0 belly claw): FORMAT brief for the independent author

Flag `vla_grasp` (off). The VLA replaces ONLY the grasp phase: after the robot has landed over the box (classical flight,
classical land-over), it re-centres the body over the box, lowers to the palm stop, closes the claw and lifts the box with
the legs. Flight, the land-over and every safety rule stay classical. Pattern: Gurdy 3.0's `docs/vla_heldout_format.md`.

The suite is written **before any VLA training or evaluation** (the 300 teacher demos were recorded 2026-12-03 from seeds;
the author never sees them), committed alone, its sha256 recorded, and never used for training or tuning. The assistant does not open it: it sees the sha256, the loader's error lines (case id only) and, after
a run, totals.

## What one case is

One grasp try in Gazebo (world `empty`, the 80 g box, 50 x 50 x 40 mm, palm stop on):
1. The box is set at the pose you choose (position + yaw).
2. The robot flies from its start and lands over the box at the landing offset you choose (the classical land-over refuses
   an offset over 3 cm from the box centre; held-out cases: offset radius <= 2 cm).
3. The grasp controller runs: today's scripted re-centre + close + lift, or the VLA.
4. Simulator ground truth scores the try: success = the box is held and rose >= 5 mm with the body, still held 5 s after the
   lift; otherwise missed / slipped / dropped; plus a knocked-over flag (box tilted > 30 deg or moved > 3 cm before the close).

## File

Save it as `ros2_ws/src/gurdy4_modes/config/vla_grasp_heldout_v1.yaml` and give it to the user, who commits it. About 30
cases is a suggestion.

```yaml
name: vla_grasp_heldout_v1
author: "<who wrote it>"                  # e.g. independent coach chat
written: 2026-12-04
cases:
  - id: k01                               # unique short string
    box_xy: [1.40, -0.20]                 # metres, map frame; open floor, x 0.8..2.2, y -0.8..0.8
    box_yaw_deg: 4                        # -8..8 (the scripted teacher's envelope; see the note below)
    land_offset: [0.010, -0.008]          # metres, where the land-over aims relative to the box centre (map frame);
                                          #   radius <= 0.020 (the classical check refuses > 0.03)
    note: "turned 4 deg, landed front-right"   # optional
```

**Update 2026-12-03 night (INC-2026-12-03-13):** the scripted teacher squares the body to the box with every foot planted,
so it cannot handle large box yaws (Gazebo: hip-yaw limit). Demos use |yaw| <= 5 deg and offsets <= 15 mm; held-out cases:
|yaw| <= 8 deg, offset radius <= 20 mm (a little outside the demos, inside what the classical land-over allows).

## Rules for the author

- Vary three things: the box position (spread over the area, a few near its edges), the yaw (0, small, near +-8 deg), and the
  landing offset (centre, near the 2 cm radius in different directions, diagonals).
- Do not reuse training placements. The demos come from seeds below 10000 (`gurdy4_core/vla_record.py`: box x 1.0..2.0,
  y -0.6..0.6, yaw +-5 deg, offset radius <= 1.5 cm), so you don't need to know them: write your own values.
  Put at least a third of the cases OUTSIDE the training ranges but inside the case limits above (x 0.8..1.0 or 2.0..2.2,
  |y| 0.6..0.8, |yaw| 5..8 deg, offset radius 15..20 mm).
- Only the fields above; no expected outcomes (ground truth scores every case).
- The suite is spent after its first scored run; afterwards it is regression only.

## What happens with it

- A loader checks the file and reports problems by case id only (field out of range, unknown key).
- Both controllers run every case on the same commit, 3 runs at the end (project rule 1: mean, range, failures with root
  causes).
- The decision rule is fixed before the run, in the VLA plan: the VLA must not be worse than the scripted grasp on
  successes, knocked-over, dropped and false "secured" claims, must run at >= 10 Hz on the laptop GPU within the VRAM
  budget, and the claw mission end to end must not get worse. Otherwise the scripted grasp stays.
