#!/usr/bin/env bash
# Runs INSIDE the gurdy2/ros:jazzy container (called by scripts/first_flight.sh; not meant to be run on the host).
#   $1 = output dir (relative to the repo). Build -> launch headless Gazebo -> wait for odometry -> fly -> clean up.
set -uo pipefail
OUT="$1"
cd /home/ubuntu/gurdy4
set +u; source /opt/ros/jazzy/setup.bash; set -u     # ROS setup files use unset variables (fails under set -u)
step() { echo "[inside $(date +%H:%M:%S)] $*"; }

step "colcon build (gurdy4_description, gurdy4_bringup) -> $OUT/build.log"
( cd ros2_ws && colcon build --packages-select gurdy4_description gurdy4_bringup ) > "$OUT/build.log" 2>&1 \
  || { step "BUILD FAILED (tail of build.log):"; tail -30 "$OUT/build.log"; exit 2; }
set +u; source ros2_ws/install/setup.bash; set -u

step "xacro check (rigid land-pose legs)"
xacro ros2_ws/src/gurdy4_description/urdf/gurdy4.urdf.xacro gazebo:=true rigid_legs:=land > "$OUT/gurdy4.urdf" 2> "$OUT/xacro.log" \
  || { step "XACRO FAILED:"; cat "$OUT/xacro.log"; exit 2; }
command -v check_urdf >/dev/null && check_urdf "$OUT/gurdy4.urdf" > "$OUT/check_urdf.log" 2>&1

step "launch headless Gazebo (empty.sdf) + spawn + bridge -> $OUT/launch.log"
setsid ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf rigid_legs:=land spawn_z:=0.18 > "$OUT/launch.log" 2>&1 &
LPID=$!
cleanup() { step "shutting down Gazebo"; kill -INT -"$LPID" 2>/dev/null; sleep 3; kill -KILL -"$LPID" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; true; }
trap cleanup EXIT

step "waiting for /gurdy4/odom (up to 90 s)"
if ! timeout 90 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1; then
  step "NO ODOMETRY: spawn / plugin / bridge problem. Last launch.log lines:"; tail -40 "$OUT/launch.log"
  ros2 topic list > "$OUT/topics.txt" 2>&1; exit 2
fi
ros2 topic list > "$OUT/topics.txt" 2>&1
step "odometry is up; flying"
python3 scripts/first_flight.py --enable-flight --out "$OUT" --wall-timeout 300
RC=$?
grep -iE "error|warn" "$OUT/launch.log" | grep -v "^$" | head -40 > "$OUT/launch_warnings.txt" || true
exit $RC
