# Ground commands -> the gurdy4 robot: what blocks it, and the plan

Written 2026-12-01 (CPU only, nothing built). Today the router sends every non-flight request to Gurdy 3.0's unchanged
agent (`gurdy4_modes/brain/g3.py: make_g3_agent`), which runs on **its own mock world** (`brain.eval.harness.build_world`):
"walk to the kitchen" gets a plausible reply and moves nothing on the gurdy4 robot.

## What blocks it
1. **No adapter.** Gurdy 3.0's tools call a `RobotBackend` protocol (26 methods: walk, turn, go_to, find, explore, patrol,
   inspect, return_home, stop, mission_control, schedule, where_is, whats_nearby, where_am_i, relation, path_check,
   status, why, recall, describe_view, report, no_go_zone, save_place, now, poll_events, known_places). Nothing implements
   it on gurdy4's ModeManager + World3D.
2. **Its world is not ours.** Places and objects come from Gurdy 3.0's mock spec, not lab4_air (`maps/lab4_air.places.yaml`,
   `docs/data/lab4_air/lab4_air_gt.json`).
3. **A ground request must never fly.** `go_to("table")` on lab4_air is reachable only by flying. The adapter must refuse
   with the reason ("I can only get there by flying: say fly to the table") and never start a flight from the ground path.
4. **One robot, two agents.** The flight agent and the ground backend share one ModeManager: busy / stop / e-stop must be
   one state (a ground walk while flying = refused; "stop" ends whichever mission runs).
5. **Walking in Gazebo is teleported inside missions** (WalkTo `teleport_walk`); the real gentle25 crawl runs only in the
   walk check. Ground commands in Gazebo would teleport until the crawl is wired into missions.
6. **Perception tools have no gurdy4 backend.** find / explore / inspect / describe_view / whats_nearby-by-camera need
   Gurdy 3.0's YOLO / VLM stack; gurdy4 has only the belly-camera box detector. They must answer "not available on this
   robot" honestly (or from the map, labelled as the map).
7. **No tests for it.** The Gurdy 3.0 red-team results cover its agent on its mock world, not ground motion on gurdy4.

## Plan (flag `brain_ground_backend`, off; each step tests first)
* **G1 adapter (CPU):** `gurdy4_modes/brain/ground_backend.py`: `Gurdy4Backend` with the motion subset on ModeManager +
  World3D (walk, turn, go_to place / object by a walk-only route, return_home, stop, status, where_am_i, path_check, why,
  now, poll_events, known_places); the rest return Gurdy 3.0's "not supported" Result. `missing_methods() == []`;
  fly-only goals refused (blocker 3); refused while airborne. Mock + numpy-model tests.
* **G2 world:** Gurdy 3.0's world spec built from lab4_air's ground truth (places, objects, rooms), map facts labelled
  as such (where_is, relation, whats_nearby).
* **G3 wiring:** `make_g3_agent(backend=Gurdy4Backend(...))` behind the flag; shared busy / stop with the flight agent;
  the console (`scripts/brain_console.py --flags brain_ground_backend`) shows it on the numpy model.
* **G4 tests:** a ground red-team practice set (+ `never: takeoff` on every ground case) and a ground held-out set
  written by someone else, committed before it runs (x3).
* **G5 Gazebo dev run:** on the real gentle25 crawl (wired into missions first). A teleported walk is allowed only if
  the crawl is not ready, and then every reply, summary and result file labels it "TELEPORTED walk".

**User decisions (2026-12-01):** (a) ground walking = the **real crawl preferred**; teleport only if clearly labelled;
(b) perception tools (find / explore / inspect / describe_view / camera whats_nearby) answer an honest **"not available
on this robot yet"** for now.
