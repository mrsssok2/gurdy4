# Claw run 2026-11-28 03:52 (6th Gazebo attempt): takeoff refused with the box (CPU analysis)

Run `results/claw_mission_test/20261128_035237`:
* **What worked:** grasp, lift and all four leg re-placements with the box held; coupled fingers;
  **secured_before_takeoff = 1** for the first time.
* **Then:** "take off to 0.60 m: refused: something is above or right next to the robot".

## What the check detected

* **Not a sensor.** `ModeManager.takeoff()` asks the world model (`world.obstacle_top(x, y, 0.35 m)`). There is no
  ray or ToF in this path.
* **What it hit:** the only obstacle in that world was the box, registered at its spawn point (1.500, 0.000),
  radius 35.5 mm, height 40 mm. The robot stood at (1.4798, -0.0035): **20.5 mm away, bearing ~190 deg**, directly
  over it.
* **Where the real box was** (box odometry in the trace): in the claw, 4.5 mm from the body centre, lifted to z 0.034
  (resting 0.020), grip confirmed, 5 N. So the check saw **the carried box's stale world entry**.
* **Why the dry runs passed:** the offline backend deleted the entry when it attached the object; the Gazebo backend
  did not.
* **Self geometry:** never part of the check (the robot is not in the obstacle list).

## Fix (tests first; no threshold changed)

* `RobotState.held = (x, y, r, h)`: the held object's volume.
  * It is set only while the claw is "holding" with a confirmed grip.
  * x, y = the claw position at the moment the grip was secured. The world entry of a picked object stays where it
    was grasped while the body keeps moving: offline, the leg re-placement moved the body 5.7 cm.
  * r = the object's half-diagonal, h = its height.
* `MockWorld.obstacle_top(..., exclude=held, margin)`: an obstacle is skipped only if it fits INSIDE the held volume +
  `payload.held_exclusion_margin_m` (0.03 m, a new parameter = claw tolerance 20 mm + 10 mm), in footprint AND height.
* The offline backend no longer deletes the entry, so the dry run exercises the same path as Gazebo. It reproduced the
  refusal before the anchor fix.
* Tests:
  * the carried box is ignored;
  * at the same 20.5 mm distance, a taller post or a wider crate still refuses;
  * a second object 10 cm away still refuses;
  * a dropped box (no held volume) or an unconfirmed grip still refuses;
  * the Gazebo backend reports the volume only while secured, anchored at the grasp point.

Still unseen in Gazebo: the takeoff with the box, the flight with coupled fingers, the landing at home, the release.
