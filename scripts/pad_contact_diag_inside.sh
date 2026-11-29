#!/usr/bin/env bash
# INSIDE gurdy2/ros:jazzy (called by scripts/pad_contact_diag.sh). Arg: <out dir>
set -uo pipefail
OUT="$1"; cd /home/ubuntu/gurdy4
step() { echo "[inside $(date +%H:%M:%S)] $*"; }
set +u; source /opt/ros/jazzy/setup.bash; set -u
( cd ros2_ws && colcon build --packages-up-to gurdy4_bringup ) > "$OUT/build.log" 2>&1 || { step "BUILD FAILED"; exit 2; }
set +u; source ros2_ws/install/setup.bash; set -u
SHARE=$(ros2 pkg prefix gurdy4_bringup)/share/gurdy4_bringup
step "description -> SDF"
xacro "$(ros2 pkg prefix gurdy4_description)/share/gurdy4_description/urdf/gurdy4.urdf.xacro" gazebo:=true joint_ctrl:=true \
  claw_coupled:=true claw_controllers_yaml:="$SHARE/config/claw_controllers.yaml" pad_contacts:=true > "$OUT/robot.urdf"
gz sdf -p "$OUT/robot.urdf" > "$OUT/robot.sdf" 2> "$OUT/sdf_convert.log"
python3 - "$OUT/robot.sdf" > "$OUT/sdf_fingers.txt" <<'PY'
import sys, xml.etree.ElementTree as ET
m = ET.parse(sys.argv[1]).getroot().find("model")
for p in m.findall("plugin"):
    print("model plugin:", p.get("filename"), p.get("name"))
for link in m.findall("link"):
    if "finger" in link.get("name"):
        print("link", link.get("name"), "collisions:", [c.get("name") for c in link.findall("collision")])
        for s in link.findall("sensor"):
            print("  sensor", s.get("name"), s.get("type"), "topic:", s.findtext("topic"), "contact/collision:", s.findtext("contact/collision"),
                  "contact/topic:", s.findtext("contact/topic"))
PY
cat "$OUT/sdf_fingers.txt"
step "launch headless Gazebo (pad_contacts:=true)"
setsid ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf joint_ctrl:=true claw_coupled:=true pad_contacts:=true spawn_z:=0.19 > "$OUT/launch.log" 2>&1 &
LPID=$!
cleanup() { kill -INT -"$LPID" 2>/dev/null; sleep 3; kill -KILL -"$LPID" 2>/dev/null; true; }
trap cleanup EXIT
timeout 90 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || { step "NO ODOMETRY"; exit 2; }
step "spawn the box under the claw, then crouch (all 12 joints to the crouch pose: finger tips ~7 mm above the floor)"
timeout 30 ros2 run ros_gz_sim create -name box -file ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf -x 0 -y 0 -z 0.021 > "$OUT/spawn_box.log" 2>&1
sleep 2
timeout 30 python3 - <<'PY' > "$OUT/crouch.log" 2>&1
import time, rclpy
from std_msgs.msg import Float64
rclpy.init(); n = rclpy.create_node("pad_diag_crouch")
pubs = {f"{j}_{i}": n.create_publisher(Float64, f"/gurdy4/joint/{j}_{i}/cmd", 10) for i in range(4) for j in ("hip_yaw", "hip_pitch", "knee")}
pose = {"hip_yaw": 0.0, "hip_pitch": -0.45, "knee": 0.45}
t0 = time.time()
while time.time() - t0 < 6.0:                      # keep publishing (bridge discovery), ~6 s
    for k, p in pubs.items():
        p.publish(Float64(data=pose[k.rsplit("_", 1)[0]]))
    rclpy.spin_once(n, timeout_sec=0.05)
print("crouch commanded"); rclpy.shutdown()
PY
step "crouch: $(tail -1 "$OUT/crouch.log")"
step "close the claw (squeeze -5 N)"
for k in 1 2 3; do timeout 10 ros2 topic pub --once /claw_controller/commands std_msgs/msg/Float64MultiArray "{data: [-5.0]}" > /dev/null 2>&1; sleep 1; done
sleep 2
timeout 10 gz topic -l > "$OUT/gz_topics.txt" 2>&1
grep -i contact "$OUT/gz_topics.txt" | tee "$OUT/gz_contact_topics.txt"
for t in $(cat "$OUT/gz_contact_topics.txt"); do
  f="$OUT/gz_echo_$(echo "$t" | tr '/' '_').txt"
  timeout 10 gz topic -i -t "$t" > "${f%.txt}_info.txt" 2>&1
  timeout 6 gz topic -e -t "$t" -n 1 > "$f" 2>&1
  step "gz $t: $(wc -c < "$f") bytes; publishers: $(grep -c tcp "${f%.txt}_info.txt" 2>/dev/null)"
done
for side in left right; do
  timeout 6 ros2 topic echo --once /gurdy4/pad_$side/contacts > "$OUT/ros_echo_$side.txt" 2>&1
  step "ros /gurdy4/pad_$side/contacts: $(wc -c < "$OUT/ros_echo_$side.txt") bytes"
done
timeout 10 ros2 topic echo --once /gurdy4/joint_states sensor_msgs/msg/JointState > "$OUT/joint_states.txt" 2>&1
timeout 5 gz topic -e -t /world/empty/pose/info -n 1 > "$OUT/poses.txt" 2>&1
step "done"
