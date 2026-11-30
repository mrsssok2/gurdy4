# Demo video runbook: Gurdy 4.0 walk -> fly -> grab -> fly home -> release (60-90 s)

Written 2026-11-30 (CPU only; nothing in this file was run tonight). For the user, recording on the Windows laptop. The
Gazebo GUI runs in WSLg; Windows records the window.

## What exists today, and what does not
| piece | state |
|---|---|
| GUI claw mission (`scripts/view_claw_mission.sh`): fly to the box, land over it, crouch, re-centre, grab, fly home, land, release, stand | **works**: viewing runs on 2026-11-28 and 2026-11-30 (PASS, ~64 s of mission); empty world, follow camera from a low side offset |
| Walking on the robot's own legs (gentle25 crawl, flag `gentle_crawl`) | **headless only** (`scripts/walk_check_test.sh`, PASS 2026-11-29); 0.043 m/s, so 0.4 m takes ~10 s |
| Walk **then** take off in one run | **NOT RUN in Gazebo** (mode_switch teleports its walking legs; the crawl has never been followed by a takeoff) |
| Claw mission in `lab4_air` (rooms, 2.5 m walls) | **NOT RUN in Gazebo** (only the VLN dev script uses lab4_air, and it is NOT RUN) |
| A moving / scripted camera path | not built: the viewer sets ONE follow offset |

So the honest options are:

* **Option A (works today, recommended for a first video):** the GUI claw mission in the empty world (fly -> grab -> fly
  home -> release, ~64 s), plus a short walking clip. The walking clip needs a GUI run of the walk check: no GUI script
  exists yet. Join the two clips in the editor, and label the cut ("walking: separate run").
* **Option B (the full story in one take, needs work + 1 dev run):** a `demo` mission = `WalkTo` 0.4 m with the crawl ->
  the claw mission, and a phase-driven camera. CPU work ~1-2 h (mission + offline dry run + a DRY=1 test), then **one GUI
  dev run under the lock**. A walk -> takeoff has never run in Gazebo, so this is a new dev run, not a replay of a pass.
  Not in the scored test set; nothing held-out changes.

## Option A: step by step

### 1. Before (Windows + WSL)
1. Close heavy apps; plug in the charger (Windows "Best performance" power mode); WSL has 8 GB.
2. Check that the machine is free (rule 3: one heavy job at a time):
   ```
   cd ~/projects/gurdy4
   scripts/gpu_lock.sh status          # must say: free
   docker ps --format '{{.Names}}'     # no gurdy3_* / gurdy4_* containers
   ```
   The script waits on the lock itself anyway; never start it because "docker ps is empty".
3. Dry run (seconds, no GUI): `DRY=1 scripts/view_claw_mission.sh` -> "PASS".
4. Display: 1920x1080 if possible; Windows scaling 100 % makes the Gazebo window easiest to frame.

### 2. Recorder (Windows 11), pick one
* **Snipping Tool video** (built in, recent Windows 11): `Win + Shift + R`, drag a rectangle around the Gazebo window,
  press Start; Stop in the toolbar; the MP4 is saved from the Snipping Tool window (Save as). Simplest; region only.
* **Xbox Game Bar:** `Win + Alt + R` starts / stops recording of the focused window; files go to
  `C:\Users\<you>\Videos\Captures`. WSLg windows are remote-app windows: if Game Bar refuses to record them ("gaming
  features aren't available"), use another recorder.
* **OBS Studio** (free, most control): Sources -> "Window Capture" (pick the Gazebo window) or "Display Capture"; Output
  1920x1080, 30 fps, MP4 (or MKV, then File -> Remux). Best if you also want a title card or picture-in-picture.

None of these was tested on this laptop with a WSLg window; try a 5 s test recording of any WSLg window first.

### 3. Record the claw mission
1. `scripts/view_claw_mission.sh` (waits on the GPU lock; first build ~1-2 min).
2. When the window appears, the log says `camera: following gurdy4 from the side (low)`, then
   **"12 s to arrange the window / start your screen recording..."**: put the window where you want it, start the
   recorder now.
3. What you will see (~64 s): takeoff to 0.6 m -> flight to the red box 1.5 m away -> landing over the box (2-3 mm) ->
   crouch, small re-centre shuffle -> fingers close (box secured) -> legs to the land pose -> takeoff with the 80 g box
   -> flight home -> landing -> release -> stand.
4. Stop the recording when the log prints `done`. The window stays open 60 s; close it early with
   `docker stop gurdy4_view` (only that container). The run's summary + trace stay in `results/viewing_only/claw_<stamp>/`.
5. If the camera did not follow ("camera follow not available"): right-click the robot in the GUI's entity tree ->
   Follow, then use the mouse to set the angle; or re-run.

### 4. Walking clip (Option A's second clip)
No GUI walk viewer exists. Smallest change (CPU, ~15 min, not done tonight): a `GUI=1` switch for
`scripts/walk_check_test.sh` that passes `gui:=true` and the same follow-camera service calls. Then one GUI run under the
lock: 0.5 m forward + 0.3 m sideways, ~20 s. Use ~10 s of it in the video.

### 5. Edit (Windows: Clipchamp, built in; or DaVinci Resolve / Shotcut)
Target 60-90 s:
| time | clip | caption |
|---|---|---|
| 0-3 s | title card | "Gurdy 4.0: walks, flies, carries (Gazebo simulation)" |
| 3-13 s | walking clip | "walking on its own legs (crawl gait)" (+ "separate run" if Option A) |
| 13-25 s | takeoff + flight to the box | "flies to the box (0.6 m)" |
| 25-45 s | landing over the box, crouch, re-centre, grab | "lands over it, centres, grabs (palm stop)" |
| 45-65 s | takeoff with the box, flight home, landing | "carries 80 g home" |
| 65-75 s | release + stand | "releases and stands" |
| 75-80 s | end card | measured numbers only, e.g. "held-out claw v6: 3/3; landing 2.3 mm; touchdown 0.17 m/s" |

Speed up the slow crouch / leg phases 2x if needed, and label them ("2x"). Captions say "simulation". Numbers come from
`docs/results/`, never from the video.

## Option B: one-take demo (to build later, under the usual rules)
1. CPU: `demo_mission()` = `WalkTo(0.4 m)` (gentle_crawl on for this run only) -> `claw_mission(...)`; `scripts/view_demo_mission.sh`
   (a copy of the claw viewer with `GURDY4_RUN_FLAGS` + `gentle_crawl`, DRY=1 honoured before the lock); an offline dry
   run + a test that DRY=1 takes no lock.
2. Camera path: the same follow service, with the offset changed per mission phase (`gz service -s /gui/follow/offset`),
   e.g. walking: side, low (0, -0.9, 0.12) -> flight: behind and above (-1.2, -0.6, 0.6) -> grab: close, low (0.3, -0.6,
   0.05) -> flight home: wide (-1.5, -1.5, 0.9) -> release: side, low. The mission's step log (`start: ...` lines) drives
   the switch. Not built; the service call itself works today (one offset).
3. Gazebo: ONE GUI dev run under the lock and the quiet-machine rule. If the walk -> takeoff fails, root-cause it, log an
   incident, and fall back to Option A.
4. `lab4_air` instead of the empty world: walls and doors make a better backdrop, but the claw mission has never run
   there (box spawn spot, camera clipping through 2.5 m walls, the 1.5 m flight cap). Do it only after Option B works in
   the empty world, with its own dev run.
