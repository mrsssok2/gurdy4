#!/usr/bin/env python3
"""First flight: arm -> climb to 1 m -> settle 3 s -> hover 10 s -> land -> disarm; saves a log + PASS/FAIL.

Two backends, same mission code (gurdy4_flight.first_flight) and the same outputs:
  * ROS / Gazebo (default; inside the container, started by scripts/first_flight.sh):
      sub /gurdy4/odom (nav_msgs/Odometry, gz OdometryPublisher via ros_gz_bridge)
      pub /gurdy4/cmd_vel_air (geometry_msgs/Twist) -> gz MulticopterVelocityControl, /gurdy4/flight_enable (Bool)
  * --offline: the numpy rigid-body model + the plugin stand-in (docs/flight_control.md); seconds, no ROS. The
    dry run of the logic; a pass here is NOT a physics pass.

Outputs in --out DIR: flight_log.csv, summary.json, summary.md. Exit code 0 = PASS, 1 = FAIL, 2 = error / no data.
Flight needs the flag flight_enabled; it is off in config/flags.yaml and turned on for this run only by
--enable-flight (CLAUDE.md rule 2).
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/gurdy4_flight"))
sys.path.insert(0, str(ROOT))

import yaml  # noqa: E402

from gurdy4_flight.first_flight import COLUMNS, Mission, evaluate, load_cfg, summary_md  # noqa: E402


def write_outputs(m: Mission, out: Path, backend: str) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "flight_log.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(COLUMNS)
        for r in m.rows:
            w.writerow([f"{x:.5f}" if isinstance(x, float) else x for x in r])
    res = evaluate(m)
    res["backend"] = backend
    res["config"] = m.cfg
    (out / "summary.json").write_text(json.dumps(res, indent=2, default=float))
    (out / "summary.md").write_text(summary_md(res, f"First flight ({backend})"))
    print(summary_md(res, f"First flight ({backend})"))
    print(f"log: {out}")
    return res


def rot_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: R[k, k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def run_offline(cfg, out: Path, noise_v=0.05, seed=0, wind=0.0, thrust_scale=1.0, flags=None) -> dict:
    import numpy as np

    from gurdy4_flight.control import VelocityController, load_gains
    from gurdy4_flight.quad_model import QuadModel, make_params
    vg, _ = load_gains()
    P = make_params("land")
    P.kf *= thrust_scale                         # tests: weak motors
    model = QuadModel(P)
    vc = VelocityController(P, vg)
    rng = np.random.default_rng(seed)
    m = Mission(cfg, flags=flags or {})
    dt, ctrl_div = 0.002, 2
    mis_div = int(round(1.0 / cfg["sequence"]["control_hz"] / dt))
    f = np.zeros(4)
    k = 0
    model.wind[:] = (wind, 0.0, 0.0)
    while not m.done and model.t < cfg["sequence"]["total_timeout_s"] + 40.0:
        if k % mis_div == 0:
            c = m.step(model.t, model.p.copy(), rot_to_quat(model.R))
            vc.enable(c.enable)
            vc.command(c.vx, c.vy, c.vz, yaw_rate=c.yaw_rate)
        if k % ctrl_div == 0:
            v_meas = model.v + rng.normal(0, noise_v, 3) if noise_v else model.v
            f = vc.update((model.p, v_meas, model.R, model.w), dt * ctrl_div, model.thrust_max_now())
        model.step(dt, f)
        k += 1
    return write_outputs(m, out, "offline numpy model (NOT Gazebo)")


def run_ros(cfg, out: Path, wall_timeout_s: float, flags=None) -> dict:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool

    rclpy.init()
    node = Node("gurdy4_first_flight", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    pub_v = node.create_publisher(Twist, "/gurdy4/cmd_vel_air", 10)
    pub_e = node.create_publisher(Bool, "/gurdy4/flight_enable", 10)
    m = Mission(cfg, flags=flags or {})
    st = {"last_wall": None, "n": 0, "enabled": None}
    div = max(1, int(round(100 / cfg["sequence"]["control_hz"])))         # odom at 100 Hz -> control at 50 Hz

    def send(c):
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.z = float(c.vx), float(c.vy), float(c.vz), float(c.yaw_rate)
        pub_v.publish(tw)
        pub_e.publish(Bool(data=bool(c.enable)))

    def on_odom(msg):
        st["last_wall"] = time.monotonic()
        st["n"] += 1
        if st["n"] % div or m.done:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        send(m.step(t, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    node.create_subscription(Odometry, "/gurdy4/odom", on_odom, 20)
    t_start = time.monotonic()
    stale = cfg["abort"]["odom_stale_s"]
    try:
        while rclpy.ok() and not m.done:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if st["last_wall"] is None and now - t_start > 60.0:
                m.abort_reason = "no odometry on /gurdy4/odom for 60 s (bridge / spawn problem)"
                m.phase = "error"
            elif st["last_wall"] is not None and now - st["last_wall"] > max(stale, 2.0):
                m.odom_stale()                       # sim time may be slower than wall: allow 2 s of wall time
                if now - st["last_wall"] > 10.0:
                    m.abort_reason += "; odometry lost for 10 s"
                    m.phase = "error"
            if now - t_start > wall_timeout_s:
                m.abort_reason = m.abort_reason or f"wall-clock timeout {wall_timeout_s:.0f} s"
                m.phase = "error"
    finally:
        for _ in range(5):                            # disarm on every exit path (on the ground or not)
            pub_v.publish(Twist())
            pub_e.publish(Bool(data=False))
            rclpy.spin_once(node, timeout_sec=0.05)
        res = write_outputs(m, out, "Gazebo (gz MulticopterVelocityControl)")
        node.destroy_node()
        rclpy.shutdown()
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--enable-flight", action="store_true", help="turn the flight_enabled flag on for this run only")
    ap.add_argument("--wall-timeout", type=float, default=300.0)
    ap.add_argument("--wind", type=float, default=0.0, help="offline only: steady wind (m/s)")
    a = ap.parse_args(argv)
    flags = yaml.safe_load((ROOT / "config/flags.yaml").read_text())
    if a.enable_flight:
        flags["flight_enabled"] = True
    if not flags.get("flight_enabled"):
        print("refused: flight_enabled is off (config/flags.yaml). Pass --enable-flight for this run.")
        return 2
    out = a.out or ROOT / "results/first_flight" / time.strftime("%Y%m%d_%H%M%S")
    cfg = load_cfg()
    res = run_offline(cfg, out, wind=a.wind, flags=flags) if a.offline else run_ros(cfg, out, a.wall_timeout, flags)
    if res["pass"]:
        return 0
    return 2 if res["checks"]["alt_err_max_m"]["value"] is None else 1     # 2: never hovered (setup / spawn error)


if __name__ == "__main__":
    sys.exit(main())
