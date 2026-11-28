#!/usr/bin/env bash
# VIEWING ONLY (not a scored test): Gazebo GUI over WSLg, first-flight mission (arm -> climb 1 m -> hover 10 s ->
# land -> disarm), then the walk -> fly -> walk route once. Nothing is written to results/: outputs go to /tmp inside
# the container (discarded). Image gurdy2/ros:jazzy, used read-only (docker run --rm, nothing committed to it).
#   scripts/view_first_flight.sh          # opens the window; closes itself 10 min after start
#   close early: docker stop gurdy4_view
set -euo pipefail
cd "$(dirname "$0")/.."
AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
[ "$AVAIL" -ge 1500 ] || { echo "REFUSED: ${AVAIL} MB available (< 1500)"; exit 3; }
source "$(dirname "$0")/lib_gpu_lock.sh"
gpu_lock_acquire                  # shared GPU lock for the whole viewing run (waits; refuses if the file is missing)
docker run --rm --init --name gurdy4_view --memory 5g \
  -e DISPLAY="${DISPLAY:-:0}" -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER="${GZ_GALLIUM_DRIVER:-d3d12}" \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${GPU_ADAPTER:-NVIDIA}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=46 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=gurdy4_view \
  -v /mnt/wslg:/mnt/wslg -v /mnt/wslg/.X11-unix:/tmp/.X11-unix -v /usr/lib/wsl:/usr/lib/wsl:ro --device /dev/dxg \
  -v "$PWD":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 gurdy2/ros:jazzy bash -c '
set +u; source /opt/ros/jazzy/setup.bash
( cd ros2_ws && colcon build --packages-up-to gurdy4_bringup ) > /tmp/build.log 2>&1 || { tail -20 /tmp/build.log; exit 2; }
source ros2_ws/install/setup.bash
ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf rigid_legs:=land spawn_z:=0.18 gui:=true > /tmp/launch.log 2>&1 &
timeout 120 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || { echo "no odometry"; tail -30 /tmp/launch.log; exit 2; }
echo "[view] Gazebo is up. 20 s to find the robot (at the origin) before takeoff..."; sleep 20
echo "[view] 1/2 first flight: arm -> 1 m -> hover 10 s -> land"
python3 scripts/first_flight.py --enable-flight --out /tmp/view/first_flight | grep -E "PASS|FAIL|Events"
echo "[view] 10 s pause, then 2/2 walk (teleport) -> fly 3 m -> walk (teleport), plus an aborted flight"; sleep 10
python3 scripts/mission_test.py --mission mode_switch --out /tmp/view/mode_switch | grep -E "^# |^## "
echo "[view] done. The window stays open for 6 more min (or: docker stop gurdy4_view)."
sleep 360'
