"""Gurdy 4.0 VLN ROS node (flag vln): text command in -> VLN plan -> mission steps on the existing ModeManager -> replies.

Topics (std_msgs/String):
  /gurdy4/vln/command   in    "fly over the blue barrel and land near the red barrel", "pick up the orange cone", "stop"
  /gurdy4/vln/reply     out   the honest reply: plan summary, refusal ("battery 35 % is below the 40 % needed to take
                              off"), "Done: ...", "Failed: <reason>"
  /gurdy4/vln/plan      out   the plan as JSON (blocks, modes, altitudes, battery projection, decide() reasons)
Robot side: the same backend as the mission tests (gurdy4_flight.ros_robot.RosRobot on Gazebo: odometry, flight twist,
teleported walking unless gentle_crawl, the claw) and the same ModeManager (every safety rule unchanged).

The node is a thin shell: VLNNode moves strings between a transport and gurdy4_modes.vln_server.VLNServer, and steps
robot -> manager -> mission. Commands arrive in ROS callbacks during the robot's spin and are QUEUED, then handled in
the control loop (never re-entrant inside a step).

    python3 -m gurdy4_flight.vln_node --world lab4_air      # inside the Gazebo container, after sim.launch.py
NOT RUN in Gazebo yet (scripts/vln_dev_run.sh, queued for 2026-11-29). Tests: a fake rclpy-style node + the numpy robot.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
for p in (ROOT, ROOT / "ros2_ws/src/gurdy4_modes", ROOT / "ros2_ws/src/gurdy4_walk", ROOT / "ros2_ws/src/gurdy4_flight"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gurdy4_modes.config import load_all  # noqa: E402
from gurdy4_modes.manager import ModeManager  # noqa: E402
from gurdy4_modes.mock import MockWorld, Obstacle  # noqa: E402
from gurdy4_modes.vln import VLN4Planner  # noqa: E402
from gurdy4_modes.vln_server import VLNServer  # noqa: E402
from gurdy4_modes.world3d import World3D  # noqa: E402

CMD, REPLY, PLAN = "/gurdy4/vln/command", "/gurdy4/vln/reply", "/gurdy4/vln/plan"
GT = {"lab4_air": ROOT / "docs/data/lab4_air/lab4_air_gt.json",
      "lab4_air_fetch": ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json"}   # + box_fetch: a real fetch target
VLN_FLAGS = ("vln", "flight_enabled", "auto_mode_choice")


def manager_world(gt: dict) -> MockWorld:
    """The ModeManager's world (geofence, landing checks, people) from the same ground truth World3D plans on."""
    obs = [Obstacle(o["x"], o["y"], o["footprint"].get("r") or max(o["footprint"]["size"]) / 2, o["top"], o["name"])
           for o in gt["objects"] if o.get("z0", 0.0) < 0.01]
    obs += [Obstacle((p["rect"][0] + p["rect"][2]) / 2, (p["rect"][1] + p["rect"][3]) / 2,
                     max(p["rect"][2] - p["rect"][0], p["rect"][3] - p["rect"][1]) / 2, p["top"], p["name"]) for p in gt["platforms"]]
    return MockWorld(rooms={k: tuple(v) for k, v in gt["rooms"].items()}, ceiling_m=gt["ceiling_m"], obstacles=obs,
                     people=[(p["x"], p["y"]) for p in gt["people"]])


class RosTransport:
    """std_msgs/String pub/sub on an rclpy node (or anything with the same create_publisher / create_subscription)."""

    def __init__(self, node):
        from std_msgs.msg import String
        self.String = String
        self.node = node
        self.pub_reply = node.create_publisher(String, REPLY, 10)
        self.pub_plan = node.create_publisher(String, PLAN, 10)
        self._pub_cmd = None

    def on_command(self, cb):
        self.node.create_subscription(self.String, CMD, lambda msg: cb(msg.data), 10)

    def say(self, text):
        self.pub_reply.publish(self.String(data=str(text)))

    def publish_plan(self, js):
        self.pub_plan.publish(self.String(data=str(js)))

    def send_command(self, text):
        """For the dev run / tests: publish on the command topic (it comes back through the subscription)."""
        if self._pub_cmd is None:
            self._pub_cmd = self.node.create_publisher(self.String, CMD, 10)
        self._pub_cmd.publish(self.String(data=str(text)))


class VLNNode:
    def __init__(self, robot, world, cfg, flags, rcfg, w3, transport, home=None, settle=None):
        self.robot, self.transport = robot, transport
        self.mm = ModeManager(robot, world, cfg, flags, rcfg)
        self.planner = VLN4Planner(w3, cfg, flags, rcfg)
        self.server = VLNServer(self.mm, self.planner, claw=getattr(robot, "claw", None), say=transport.say,
                                publish_plan=transport.publish_plan, home=home)
        self.queue: list = []
        transport.on_command(self.queue.append)
        if settle:
            settle(robot, self.mm)

    def step(self, dt=0.05):
        self.robot.step(dt)                      # Gazebo: spins rclpy (command callbacks fill the queue here)
        while self.queue:
            self.server.on_command(self.queue.pop(0))
        self.mm.tick(dt)
        self.server.tick(dt)


def run_flags(extra=()):
    env = os.environ.get("GURDY4_RUN_FLAGS", "").replace(",", " ").split()
    return {f: True for f in (*VLN_FLAGS, *env, *extra)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", default="lab4_air", choices=sorted(GT))
    ap.add_argument("--start", type=float, nargs=2, default=(0.0, 0.0))
    a = ap.parse_args(argv)
    import json
    from gurdy4_flight.mission_runs import _settle
    from gurdy4_flight.ros_robot import RosSession
    gt = json.loads(GT[a.world].read_text())
    cfg, flags, rcfg = load_all(**run_flags())
    w3 = World3D(gt, cfg, speeds=rcfg["speeds"])
    world = manager_world(gt)
    with RosSession(world=a.world, rigid=True) as sess:
        robot = sess.backend(cfg, flags, rcfg, world, tuple(a.start))
        node = VLNNode(robot, world, cfg, flags, rcfg, w3, RosTransport(sess.node), home=tuple(a.start), settle=_settle)
        node.transport.say("Gurdy 4.0 VLN ready.")
        try:
            while True:
                node.step(0.05)
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
