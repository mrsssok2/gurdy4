# Gurdy 4.0 walking eval: `scripted_crawl` / `scripted_crawl` (MuJoCo, deterministic, no obs noise)

| scenario | command (vx, vy, wz) | mean (vx, vy, wz) | tracking error per gait cycle: |v_xy| m/s, |wz| rad/s | per-step error (stride surges incl.) | falls / min | torque % of rating, mean: yaw, pitch, knee | torque % max | steps with a joint > 90 % |
|---|---|---|---|---|---|---|---|---|
| forward 0.10 m/s | (0.1, 0.0, 0.0) | (+0.057, -0.001, +0.020) | 0.046, 0.043 | 0.303, 0.181 | 0.0 | 64, 34, 60 | 100, 100, 100 | 90 % |
| forward 0.15 m/s | (0.15, 0.0, 0.0) | (+0.057, -0.001, +0.020) | 0.095, 0.043 | 0.311, 0.181 | 0.0 | 64, 34, 60 | 100, 100, 100 | 90 % |
| backward 0.10 m/s | (-0.1, 0.0, 0.0) | (-0.077, +0.017, -0.006) | 0.036, 0.074 | 0.310, 0.213 | 0.0 | 65, 35, 61 | 100, 100, 100 | 91 % |
| sideways 0.08 m/s | (0.0, 0.08, 0.0) | (+0.003, +0.073, -0.027) | 0.024, 0.077 | 0.306, 0.217 | 0.0 | 65, 35, 61 | 100, 100, 100 | 90 % |
| turn 0.4 rad/s | (0.0, 0.0, 0.4) | (-0.008, +0.002, +0.465) | 0.014, 0.111 | 0.309, 0.192 | 0.0 | 66, 34, 62 | 100, 100, 100 | 84 % |
| stand (zero command) | (0.0, 0.0, 0.0) | (-0.000, -0.000, +0.000) | 0.000, 0.000 | 0.000, 0.000 | 0.0 | 0, 11, 0 | 97, 38, 62 | 0 % |
