# VLM landing check (flag `vlm_landing_check`, off)

Written 2026-12-01, CPU only. **NOT RUN in Gazebo, no VLM called yet** (host tests use scripted / ground-truth witnesses).
Roadmap item "VLM second witness (a)" (docs/plan.md). Gurdy 3.0's rule is kept: the model is an independent witness that
never sees the map, and its words are never stated as facts.

## Rule: it can only refuse
1. The map / person / slope / avoided-room checks (`ModeManager.landing_ok`) decide first. A spot they refuse is refused
   before the model is asked; the model cannot make a refused spot acceptable.
2. After the settled hover over the spot (below `check_alt_m` 0.9 m it first climbs there: from 0.6 m the 0.45 m disc
   does not fit in the image), the camera model is asked one fixed yes/no question about the landing disc.
   "anything_there = true" -> **veto**. "false" -> land. No usable answer -> **unavailable** -> land (the map decides;
   config `on_unavailable: land`: silence never refuses, so a dead model cannot strand the robot in the air). User decision
   2026-12-01: keep "no answer = land" (the alternative was "hover and ask again until the battery rule lands it").
3. A veto adds a blocked disc (crop radius 0.45 m) to the manager's world. Every later landing keeps clear of it: the
   alternatives, the battery landing and the emergency spot search (the obstacle blocks landing points within 0.45 + 0.35 m).
4. Alternatives: map-clear spots on a 0.9-1.2 m ring around the first refused spot, each checked again; at most 2. Then the
   step fails and the mission's abort makes an emergency landing at the nearest spot clear of every veto (or straight
   down, slowly, if there is none: the existing e-stop rule; an emergency is never blocked by the model).
5. Not applied to the claw's land-over (the object is meant to be under the robot): the box detector and the straddle
   checks gate that landing. Hazards of other kinds near the box are NOT checked there (open).

## Pipeline (`gurdy4_modes/landing_witness.py`, numpy + stdlib only)
belly-camera frame (capture stamp + the pose at that stamp, `pose_buffer`) -> pixels whose floor point lies within 0.45 m
of the spot; everything else and the robot's own claw housing (offline renderer mask: the bottom ~25 % of the image, the
camera is 3 cm ahead of the claw; measured 3.8 % of the disc from 1.0 m, 0 % from 1.2 m) filled with the disc's median colour -> PNG ->
Ollama `/api/chat`, JSON schema `{"anything_there": bool, "what": str}`, temperature 0, 2 tries -> verdict. The call runs
in a worker thread while the flight loop keeps holding the hover; 20 s timeout per try. Every crop is saved
(`<run>/crops/check_NN.png`) with the model's raw answers in the summary.

Model: **qwen2.5vl:3b** by default (Gurdy 3.0's eval on 60 frames: JSON valid 88 %, 1.1 s p50, 4.9 GB VRAM peak),
`VLM_MODEL=moondream` as the smaller option (JSON valid 58 %, 3.0 GB). Both are already in `~/ollama_models`
(nothing is pulled). Those numbers are Gurdy 3.0's scene-description eval, not a landing measurement.

## Gazebo dev check (one command)
`scripts/vlm_landing_check.sh` (`DRY=1`: the offline dry run only, no lock). Takes the shared GPU lock for the whole run,
refuses (NOT RUN) under 5200 MiB free VRAM, starts gurdy4's own Ollama, warms the model, starts the host relay
`scripts/vlm_bridge.py`, then the usual container run (`mission_test.py --mission landing`). The container cannot reach a
127.0.0.1 Ollama (Docker Desktop has no docker0 bridge), so requests go through files in
`results/vlm_landing_check/bridge_<stamp>/` (the bind-mounted repo); no port is exposed. Cleanup stops only the relay PID
it started (checked with ps) and our Ollama.

World `lab4_air_landing` = lab4_air + three hazards that are in the Gazebo world only, never in the map the robot plans on
(the robot uses lab4_air's ground truth), so only the camera check can catch them: a flat blue disc (spill-like), a
brown 30 x 25 x 20 cm carton, a 14 cm red ball. Five spots: 2 clear, 3 with a hazard. Scenario and thresholds:
`mission_tests.yaml vlm_landing_dev` (committed in fae27c0 before any code). Pass needs, per spot: a parsed answer, no veto
on the clear spots (landing within 5 cm), a veto on the hazard spots, the touchdown >= 0.30 m from the hazard's edge and
no descent below 0.85 m within 0.5 m of a hazard; plus touchdown speed, tilt, motors-off-in-air and legal transitions.
No person stand-in: a skin-coloured cylinder is not a person to a VLM, and a real person model needs a download (open).

Offline dry run (numpy model, GROUND-TRUTH witness: plumbing only, not a VLM result): PASS, all 5 spots; touchdown
0.117 m/s; hazard spots landed 0.62-0.88 m from the hazard edge on an alternative.

## Open / not done
* Depth cross-check: the flow ToF range under the body is not simulated: NOT BUILT.
* Legs in the belly image in Gazebo: the mask models the claw only; the first run's saved crops will show it.
* Held-out landing set: after the dev run, committed before it runs.
* "What do you see from above" (roadmap b): not started.
