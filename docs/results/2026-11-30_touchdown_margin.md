# 2026-11-30 touchdown margin: why 0.285-0.298 m/s against the 0.3 m/s limit (CPU analysis, INC-2026-11-30-02)

Data: the Gazebo traces of the palm-stop dev run, held-out v4 x3, the pad run, the viewing re-run and v3 try 1
(`results/claw_mission_test/20261129_*`, `results/viewing_only/claw_20261130_120539`). Grader: the fastest descent in
the last 5 cm before the feet touch (mission_runs.Recorder). Threshold 0.3 m/s unchanged.

## What the traces show
| run | landing 1 (empty, over the box): vz at 15 cm / sent twist / vz at 5 cm | landing 2 (with the box, home): vz at 5 cm | graded |
|---|---|---|---|
| v3-1, dev, v4-1 | -0.358..-0.360 / -0.40 / -0.236..-0.238 | -0.19 | 0.236-0.238 |
| v4-2, v4-3, pad, viewer | -0.381..-0.386 / -0.40..-0.41 / -0.285..-0.298 | -0.19 | 0.285-0.298 |

* **Always landing 1** (empty, the land-over onto the box). Landing 2 carries 80 g: the velocity integrator sits at
  about +0.1 m/s holding the weight and the body touches down at ~0.19 m/s.
* The descent law (manager.py, LANDING) commands -0.30 m/s above 15 cm, then -0.12 m/s. The body actually comes down
  at **0.36-0.39 m/s**: the flight node sends cmd + vi, and vi_z is about **-0.10 m/s, frozen** for the whole descent.
* The plugin's vertical velocity loop (P only) fitted on the trace: dv/dt = 2.75 (sent - v), a 0.36 s time
  constant. From 0.38 m/s the 15 cm switch leaves ~10 cm, so the body is still at 0.24-0.30 m/s at 5 cm. The speed at
  15 cm decides the grade: -0.358 -> 0.24, -0.38..-0.39 -> 0.285-0.298.

## Root cause
The velocity integrator's anti-windup (f581b72, INC-2026-11-29-06) freezes vi on an axis whenever the plugin clips what
is sent, in BOTH directions. At the start of the descent the body lags the -0.3 command, vi integrates negative until
cmd + vi reaches the plugin's 0.4 m/s vertical clamp (vi ~ -0.10), and is then frozen there although integrating the
error (-0.3 - (-0.38) = +0.08) would pull it back inside. The descent therefore runs against the 0.4 m/s clamp (0.36-0.39
measured) instead of 0.30, and the fixed 15 cm switch to 0.12 m/s is too late for a 0.36 s velocity loop.
Not the cause: ground effect (not modelled in this Gazebo setup: the motor model has no ground-effect term), payload (the
slow landing is the one WITH the box), leg compliance (the grade is taken before the feet touch).

## Proposed fixes (not applied; no threshold change)
1. **A: desaturating (conditional) integration**: while an axis is clipped, still integrate when the error would move
   cmd + vi back inside the clamp. The descent then runs at the commanded 0.30 m/s. Estimate (1-D model above, reads
   ~0.04 m/s low on the worst case): **~0.17 m/s** at 5 cm. This is the fix of the cause.
2. **B: a decelerating final approach**: vz_cmd = -clamp(0.12 + 0.9 (z - 0.05), 0.12, 0.30) (0.30 m/s at >= 25 cm, 0.12 m/s
   at <= 5 cm) instead of the step at 15 cm. Estimate with today's integrator: ~0.22 m/s.
Either behind a flag, offline tests on these traces, then one Gazebo dev run under the lock and a held-out set before it
is relied on. A touches every flight (the integrator is on in all of them): it needs the first_flight / mode_switch checks.
