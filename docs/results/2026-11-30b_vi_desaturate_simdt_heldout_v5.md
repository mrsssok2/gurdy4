# 2026-11-30 Gazebo: vi_desaturate + sim_dt dev runs and held-out v5 x3

Chain `chain_a_simdt.sh` (pid 159962) waited behind Gurdy 3.0's reruns (`vln_eval.sh`, then `queue_1129_retest`, done
13:40 UTC), then 10 min of a free lock with no gurdy3 container, then took `~/projects/.gpu_lock` once (13:50-14:10 UTC)
for: full offline suite -> one dev run each -> held-out v5 x3 (only because all dev runs passed). Both flags ON per run
(`GURDY4_EXTRA_FLAGS="vi_desaturate sim_dt"`, `config/flags.yaml` unchanged: both still default off). Every summary
lists `run_flags` with both flags (first_flight has its own controller and logs no run_flags: it uses neither flag, see
below). Held-out v5 was committed before any run (8626b05); thresholds unchanged; nothing tuned.

**Offline suite (before Gazebo):** 606 passed, 1 skipped (7 min 50 s, nice 19).

## Dev runs (1 each)
| test | result | touchdown (limit 0.3 m/s) | notes |
|---|---|---|---|
| first_flight | PASS | 0.152 | regression baseline only: its own controller, no flight-node integrator, already measured dt |
| mode_switch | PASS | route 0.169, abort 0.183 | |
| claw_mission | PASS | 0.190 | landing over the box 1.5 mm, delivered 3.6 mm, 68 s |

## Held-out v5 x3: mean / range / failures
| test | passed | touchdown m/s mean (range) | other |
|---|---|---|---|
| first_flight (hover 0.8 m) | **3/3** | 0.153 (0.151-0.155) | alt err max 2.7 mm (1.9-3.4), drift 4.1 mm (3.1-5.9), tilt 0.28 deg, landing offset 2.5 mm |
| mode_switch | **3/3** | route 0.170 (0.148-0.193); abort 0.185 (0.183-0.187) | landing offset 2.1 mm (1.0-3.2) |
| claw_mission (v5 box) | **2/3** | 0.189 (0.179-0.195), all 3 tries | landing over box 2.7 mm (1.3-4.9); passes: delivered 6.2 mm (4.6-7.7), 69.7 s |

**Touchdown margin (INC-2026-11-30-02):** the claw land-over was 0.236-0.298 m/s before (v3/v4/viewer); now
**0.179-0.195**, in all 4 claw runs today. In the trace, vi_z at 15 cm is -0.03..-0.06 (was frozen at -0.10), and vz at
15 cm is 0.32-0.34 (was 0.36-0.39). This matches the replay estimate (0.182). Every touchdown today is <= 0.195 m/s.

## Failure: claw try 1 (results/claw_mission_test/20261130_140522): "object lost from the claw" (INC-2026-11-30-03)
The safety path worked: the robot reported the loss, did an emergency landing and stood.
Chain of events from the trace:
1. The crouch leg sequence left the body **-8.7 deg** off square to the box (other runs today: -0.4..+0.8).
2. The palm-stop re-centre rotates at most 4 deg per shift and has `max_iters = 3`. Two shifts squared it to -2 deg
   with the claw 0.5 mm from the box. The third shift (about +2 deg commanded, a sub-mm move) **lurched**: yaw went to
   +4.5 deg and the body moved 18 mm in 0.35 s, then settled at +2.0 deg and **11.2 mm** off.
3. `Recentre.done()` returns True when `n >= max_iters` **without checking the residual** (TOL 3 mm). The step logged
   "done", lower-to-palm and the close went ahead.
4. The claw closed **12.9 mm off-centre along the pad faces** (passes: 2.8-4.5 mm). With 20 mm pads, the whole grip
   patch is on one side of the box centre. The box pitched 0 -> 4.3 deg over the "legs land" steps, slipped to 13.2 deg
   and sank 5.7 mm at 38.0 s (leg 3 swing). It was lost 0.6 s into the fly home.

Root cause of the failure: the re-centre silently accepts a residual larger than its tolerance after its iteration
budget. The palm-stop yaw hold spends that budget on large turns.
NOT found: why the third shift lurched (feet slip under a small yaw step is likely, not proven).
Not shown to be caused by the two flags: vi_desaturate acts only in flight, and the re-centre counts iterations, not
time. sim_dt cannot be excluded, because the leg sequence ticks on dt.
The same silent acceptance is in the earlier code (v4 passed with it). I have not checked how close v4's re-centres came to the budget.

**Proposed fix (not applied; held-out v5 is now spent, a fix needs a new held-out set):**
* The re-centre fails honestly ("cannot re-centre: 11 mm left after 3 shifts") instead of accepting. The mission can
  then re-crouch or abort the grasp before closing.
* Separate the yaw budget from the shift budget, or square the body first with its own iterations.
* Optionally, a pre-close check that the claw-to-object offset along the pads is within the pad half-width minus a
  margin.
Replay test on this trace first.

## Decision for the user
`vi_desaturate` + `sim_dt`: first_flight 3/3, mode_switch 3/3, claw 2/3. The claw failure is a re-centre defect that
predates these flags. The touchdown margin went from 0.285-0.298 to <= 0.195 m/s. Turning them on by default is the
user's call (rule 2).
