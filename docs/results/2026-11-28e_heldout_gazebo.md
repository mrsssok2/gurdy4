# Held-out Gazebo runs, 2026-11-28 (CLAUDE.md rule 1)

* **Scenarios:**
  * first_flight: its committed test, never tuned on.
  * claw_mission / mode_switch: the NEW held-out scenarios in `mission_tests.yaml` (`heldout`): claw box at (1.1, 0.9),
    home (-0.6, 0.4); mode switch from (0.5, -0.5) on a new walk / fly / walk route.
  * They were committed in 841d237 BEFORE any run.
* **Thresholds:** the committed dev pass blocks, unchanged.
* **How run:** 3 runs each, one container at a time (`scripts/heldout_runs.sh`); nothing was changed between runs.
  `docker ps` empty at the end.

| test | passes | runs |
|---|---|---|
| claw_mission (held-out scenario) | **2 / 3** | FAIL 20261128_051223, PASS 051323, PASS 051455 |
| first_flight | **3 / 3** | PASS 051620, 051656, 051732 |
| mode_switch (held-out scenario, route + abort episode) | **3 / 3** | PASS 051809, 051852, 051937 |

## Key numbers (mean, range over the passing runs)

| test | metric | mean | range | threshold |
|---|---|---|---|---|
| first_flight | altitude error max | 3.3 mm | 2.9-3.7 mm | <= 0.10 m |
| first_flight | horizontal drift max | 3.6 cm | 3.6-3.7 cm | <= 0.20 m |
| first_flight | touchdown | 0.151 m/s | 0.149-0.152 | <= 0.30 |
| first_flight | tilt max | 1.86 deg | 1.81-1.92 | <= 15 |
| mode_switch route | landing offset | 1.5 cm | 1.3-1.6 cm | <= 0.15 m |
| mode_switch route | touchdown | 0.221 m/s | 0.220-0.223 | <= 0.30 |
| mode_switch route | tilt max | 14.5 deg | 14.47-14.51 | <= 20 |
| mode_switch abort | touchdown (emergency descent) | 0.189 m/s | 0.187-0.190 | <= 0.30 |
| claw (passes) | delivered error | 2.7 cm | 2.3-3.2 cm | <= 0.15 m |
| claw (passes) | landing offset over the box | 1.7 cm | 1.70-1.74 cm | <= 2.0 cm |
| claw (passes) | touchdown | 0.193 m/s | 0.166-0.221 | <= 0.30 |
| claw (passes) | mission time | 57.0 s | 56.6-57.4 | <= 150 |

## The failure: claw run 1 (20261128_051223), "claw close: timeout 6 s"

From `trace_claw.csv`:

| run | robot-box offset at landing | at the close (after the crouch sequence) | body yaw at the close | result |
|---|---|---|---|---|
| 051223 | 18.4 mm | **34.5 mm** (dx +32.0, dy +13.0) | -0.033 rad | FAIL |
| 051323 | 17.4 mm | 23.7 mm | +0.076 rad | PASS |
| 051455 | 17.0 mm | 13.6 mm | -0.000 rad | PASS |

* **The landing was within tolerance** (18.4 mm against 20 mm).
* **The crouch leg sequence then moved the body** 27 mm in x and yawed it 0.024 rad.
* **At the close:** the fingers closed and stalled at 50.1 mm with 5 N, and centred the box in y. But the box sat 32 mm
  forward along the fingers' 20 mm width, so the overlap was about 3 mm.
* **Why not secured:** the box was 34.5 mm from the claw, outside the 3 cm "object seen" radius (the ground-truth
  stand-in for the down camera). The claw never declared it secured, and the close timed out. Rejecting a 3 mm edge
  grip is the correct behaviour.
* **Root cause:** the leg re-placement is not position-neutral. The plan assumes planted feet do not slide; in all three
  runs the body moved 1-3 cm and yawed up to 0.08 rad during the crouch. With the landing already using most of the
  claw's +-20 mm tolerance, the remaining margin is too small.
* **Not fixed here:** held-out results are not tuned on. Candidate fixes for a dev cycle:
  * re-centre over the object after the crouch (small walk / shift steps using the box position);
  * a landing that aims for < 1 cm;
  * a drift-aware sequence (closed-loop body xy during the shifts).
  * Then a NEW held-out scenario.
