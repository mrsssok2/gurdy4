# VLN for Gurdy 4.0 (flag `vln`, off)

Spoken routes ("fly over the blue barrel and land near the red barrel") -> a per-leg **walk / fly** plan, built on
**Gurdy 3.0's VLN library**, reused unchanged. Status 2026-11-28: **fake robot only** (MockRobot + ModeManager on the
lab4_air ground truth). **NOT RUN in Gazebo**, and **no LLM has been run** on the gurdy4 prompt: the tests use a fake LLM,
and the default path is the keyword parser.

## Reuse: a vendored copy, pinned
* `third_party/gurdy3_vln/` = Gurdy 3.0 branch `phase10-vln`, `brain/vln/`, at commit
  `2341ca1c8144b13c53e0ba2ef8b84b134a234101`: `plan.py` (JSON schema, validator, grounding), `world.py` (rooms / doors
  / free spots), `keyword.py` (fallback parser, unknown-landmark guard), `planner.py` (prompt, JSON schema, pre-filter),
  `metrics.py`, `prompt.txt`. Not vendored: `executor.py` and `gazebo_eval.py`, which are tied to Gurdy 3.0's backend /
  Nav2.
* `scripts/vendor_gurdy3_vln.sh` copies with `git show <commit>:<file>`. It only reads from `~/projects/gurdy3-vln`.
  `VENDOR.yaml` holds a sha256 for every file. `tests/test_vln_vendor.py` checks:
  * the hashes;
  * byte-identity with gurdy3 at the pin;
  * no monkeypatching from gurdy4;
  * that the vendored `keyword.py` never shadows the stdlib `keyword`. Only `third_party/` goes on `sys.path`, and the
    first `--check` draft tripped on exactly this.
* To move the pin, change `COMMIT` in the script, run it, then run the tests. The vendored files are never edited.
  Extensions go in `gurdy4_modes/vln.py`.

## What Gurdy 4.0 adds (`ros2_ws/src/gurdy4_modes/gurdy4_modes/vln.py`)
The Gurdy 3.0 JSON plus fields outside its schema. They are stripped before its validator runs, then checked against
the user's words in the same way:

| field | where | meaning | must be said |
|---|---|---|---|
| `"air": {"mode"}` | top | `fly` / `walk` / null | "fly", "over", "land" / "walk", "don't fly" |
| `"air": {"altitude_m"}` | top | the cruise altitude | "at 1.2 m", "at 120 cm" |
| `"over": true` | a `pass` step | fly over the landmark (the waypoint is above it) | "over the blue barrel" |
| `"land": true` | the last step | land near the landmark / in the room | "land" |

An LLM that adds, drops or changes any of these is rejected (AIR_UNSAID / AIR_DROPPED / AIR_BAD), and the keyword parser
runs instead. That parser gets the text with the air verbs mapped to Gurdy 3.0's walking words ("fly over" -> "go past",
"land near" -> "stop near"), and the air fields come from the same `air_said()` the validator uses.

**Per leg** (World3D paths + `decision.decide()`, both unchanged):
* The route is cut at every ground point. Door points are only Gurdy 3.0's routing: World3D plans its own grid path with
  the avoided rooms masked. Legs up to the next ground point form a **block**, which is one walk or one flight. A leg
  ending above a landmark stays in the air, so "fly over A, land near B" is one takeoff and one landing.
* **Altitude** = max(takeoff altitude, each fly-over landmark's top + 0.3 m clearance, the spoken altitude), checked
  against the indoor cap (1.5 m). A spoken altitude too low to clear the landmark is **refused, never raised silently**.
* **Walk or fly**: `decide()` with the battery **projected** to the start of each block, using the energy price and every
  reserve rule (walk home + 15 %, flight reserve 30 %, 40 % takeoff minimum). A block that must fly ("over" / "land") and
  can't is refused with decide()'s reasons. Execution (`vln_mission`) decides each block again with the battery at that
  moment, as RouteMission does.
* **Landing spot** for "land near X": World3D `landing_clear` (0.35 m clear, no hole / platform edge, >= 1.5 m from
  people) on rings round X out to 1.5 m, nearest first. "fly to X" uses one too if one exists. A plain "go to X" whose
  point can't be walked to (the toolbox behind the trench) switches to a landing spot near X.
* **Ground points**: Gurdy 3.0's free-spot check knows only rooms and objects. Its point is moved if it falls in the
  trench, on a platform or in an inflated obstacle.

## Honest refusals (nothing moves; a reply for the user)
| code | example | reply (shortened) |
|---|---|---|
| REFUSED | "fly over the blue barrel and land near the red barrel" at 35 % | battery 35 % is below the 40 % needed to take off |
| REFUSED | the same at 41 %, after walking to the kitchen first | (projected battery under the takeoff minimum) |
| REFUSED | "fly into the kitchen, avoid room B" | cannot walk (clutter at the D-C door); cannot fly (the A-C door is 1.17 m from the mannequin) |
| REFUSED | "go to the toolbox" with `auto_mode_choice` off | walking is impossible; flying would work: say 'fly' to confirm |
| ALTITUDE_CAP | "fly into room D at 2 m" | above the 1.50 m indoor altitude limit |
| TOO_LOW | "fly over the blue barrel at 1.0 m ..." | would not clear the blue barrel: top 0.90 m + 0.30 m |
| PERSON | "fly over the mannequin ...", "land near the mannequin" | never fly over / land within 1.5 m of a person |
| NO_LANDING_SPOT | no clear spot within 1.5 m | names the most common blocker |
| CONTRADICTION | "walk over the blue barrel and land in room D" | walk or fly? |
| Gurdy 3.0's | UNKNOWN_LANDMARK ("the shelf"), AMBIGUOUS ("the red box": room A or C), LANDMARK_NOT_FOUND, UNKNOWN_ROOM, IMPOSSIBLE | unchanged |

## Tests (offline, about 4 s)
`ros2_ws/src/gurdy4_modes/test/test_vln.py` (26) and `tests/test_vln_vendor.py` (5). They cover:
* the planner on lab4_air;
* the fake LLM: an accepted plan, and 8 bad outputs that fall back to the keyword parser;
* 3 runs on the fake robot:
  * fly over the barrel at >= 1.1 m (mock tracking), land at the spot, one arm only;
  * a walking route that never arms;
  * a re-decision at mission start that refuses the flight at 35 %.

## Limits (honest)
* **Vocabulary = Gurdy 3.0's detector classes** (box, barrel, fire_extinguisher, traffic_cone, toolbox, mannequin,
  chair). lab4_air's shelf, table, can and clutter are obstacles only: "fly over the shelf" gets "I don't know ... the
  shelf". Extending the vocabulary means a Gurdy 3.0 change and a new pin, or a gurdy4 vocabulary layer (not built).
* **The semantic map is the ground truth** (every object "seen", sigma 0). There is no perception in the loop yet.
* The flight is one constant level per block, which is World3D's simplification. The mock's FlyTo is a straight line at
  that level, so the mock test proves the plan logic, not the flight.
* No ROS node yet: the planner is a library call (`VLN4Planner.plan(text, state)` -> plan or reply; `vln_mission`).
* Not run: Gazebo, any LLM (Ollama / gurdy-sft-400) on `system_prompt4`.
