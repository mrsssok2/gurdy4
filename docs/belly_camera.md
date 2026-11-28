# Belly camera: the box pose for land-over, recentre and "object seen" (flag `belly_camera`, 2026-11-28)

**Before this, the claw mission used Gazebo's ground-truth box pose** in three places:
* the landing target over the box;
* Recentre after the crouch;
* the claw's "object seen" check.

**Now:** with `belly_camera` on, all three come from the down camera. Ground truth stays only in the grader
(`gt_object_xy()`: delivered error, the dropped-in-air track, the trace).

## Pieces

| piece | where |
|---|---|
| camera | `robot.yaml sensors.down_camera`: 3 cm forward of the claw axis, 2.6 cm under the body, pointing down, 320 x 240, hfov 1.6 rad, 10 Hz |
| xacro / launch | `down_camera:=true` renders only this camera (`cameras:=true` = both). Near clip 1 cm: the box top is 4-9 cm away at grasp range, and the gz default 0.1 m would hide it. Bridge `bridge_down_camera.yaml` -> `/gurdy4/down_camera` |
| detector | `gurdy4_walk/box_vision.py` (numpy): HSV segmentation (Gurdy 3.0's `_hsv` + floors) -> largest blob -> rays onto the box-top plane (robot roll / pitch / yaw / height from the state) -> far-edge centre with the known width |
| tracker | `VisionTracker`: keeps the reliable estimate that saw the most of the box (the box is static until grasped). "Seen" = a fresh detection + the believed centre within 3 cm of the claw |
| mission | new `Locate` step after `FlyTo`: hover until 5 reliable estimates agree within 1 cm, put the result into the world model, then `Land` there. `Recentre` and the claw use the tracker |
| offline camera | `gurdy4_walk/box_vision_sim.py`: numpy ray-caster (floor, box faces, yellow claw housing, black fingers, shading, noise). NumpyRobot renders a frame from the true state at 10 Hz when the flag is on |
| thresholds | `modes.yaml vision` |

## Why the far edge, not the centroid

* **The claw housing hides the back of the view.** The yellow housing is 1 cm behind the camera, so the rear of the
  image beyond 22.6 deg from vertical is hidden. At grasp range only the front ~3 cm of the box top is visible.
* **Side faces bias a centroid.** Side faces seen at an angle project TOWARD the camera nadir on the top plane.
* **So, per axis:**
  * the far edge (away from the nadir) is exact: centre = far edge -/+ half the width;
  * if that edge touches the housing, the fingers or the image border, the near edge is used instead, with the
    near-face projection inverted exactly;
  * if both edges are hidden, the midpoint.
* **Reliable** = >= 35 % of the width visible on both axes.

## Offline results (rendered frames: NOT Gazebo)

* **Error grid**, box offsets -3..+3 cm x -3..+3 cm, yaw +-14 deg:
  * land pose: <= 4.5 mm;
  * stand: <= 8 mm;
  * 0.6 m hover: <= 5 mm;
  * roll / pitch 3 deg: <= 8 mm.
* **Crouch:** "reliable" estimates up to 18 mm off, and the box 3 cm behind the claw is flagged unreliable. This is
  why the tracker keeps the estimate that saw more of the box.
* **The offline claw mission passes on vision:**
  * located in 0.45 s;
  * landed 8.1 mm from the box;
  * secured, delivered 4 mm from home;
  * 416 detections in 520 frames.

## Limits

* The box is assumed roughly aligned with the body (|yaw| <~ 20 deg).
* Its size and colour come from the world model.
* The robot's own pose is still Gazebo odometry (as for the whole flight stack).
* The renderer is mine, not Gazebo's. Gazebo's lighting, materials and the real near-clip are only checked by
  `scripts/claw_vision_test.sh`: **NOT RUN** (queued under the GPU lock, after tonight's runs).
* `claw_mission_test.sh` / `heldout_claw_v2.sh` are unchanged: held-out v2 runs with ground truth, as committed.
