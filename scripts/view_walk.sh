#!/usr/bin/env bash
# VIEWING ONLY (not scored): the WALK on the robot's OWN legs in the Gazebo GUI (WSLg): the scripted gentle25 crawl (flag
# gentle_crawl, on for this run only) on the joint-controlled legs, NO teleport: 0.5 m forward, then 0.3 m sideways
# (the walk check's mission, mission_tests.yaml walk_check). The GUI camera follows the robot from a low side offset.
# Summary + trace are kept in $OUT_DIR (default results/viewing_only/walk_<UTC stamp>, gitignored). GUI screenshots
# (~4/s) go to $FRAMES_DIR (default results/viewing_only/walk_frames):
#   scripts/make_gif.sh results/viewing_only/walk_frames docs/media/walk.gif
#   scripts/view_walk.sh        |   DRY=1: the offline dry run into $OUT_DIR only (mission logic, no gait; no lock / Docker / GUI)
#   close early: docker stop gurdy4_view
set -euo pipefail
cd "$(dirname "$0")/.."
OUT_REL="${OUT_DIR:-results/viewing_only/walk_$(date -u +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT_REL"
if [ "${DRY:-0}" = "1" ]; then                 # honoured BEFORE the lock, Docker or the frames dir
  PY="${PY:-.venv/bin/python}"
  echo "[view] DRY=1: offline dry run of the walk mission -> $OUT_REL (numpy model, NOT Gazebo: no gait, no lock, no GUI)"
  GURDY4_RUN_FLAGS="gentle_crawl" "$PY" scripts/mission_test.py --mission walk --offline --out "$OUT_REL" \
    > "$OUT_REL/run.log" 2>&1; rc=$?
  grep -E "^# " "$OUT_REL/run.log" | head -1; echo "[view] kept: $(ls "$OUT_REL" | tr '\n' ' ')"; exit $rc
fi
FRAMES_DIR="${FRAMES_DIR:-$PWD/results/viewing_only/walk_frames}"
rm -rf "$FRAMES_DIR"; mkdir -p "$FRAMES_DIR"
AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
[ "$AVAIL" -ge 1500 ] || { echo "REFUSED: ${AVAIL} MB available (< 1500)"; exit 3; }
source "$(dirname "$0")/lib_gpu_lock.sh"
gurdy4_gpu_lock view_walk # shared GPU lock for the whole viewing run (waits)
docker run --rm --init --name gurdy4_view --memory 5g \
  -e DISPLAY="${DISPLAY:-:0}" -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER="${GZ_GALLIUM_DRIVER:-d3d12}" \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${GPU_ADAPTER:-NVIDIA}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=47 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=gurdy4_view \
  -e GURDY4_RUN_FLAGS="gentle_crawl" \
  -v /mnt/wslg:/mnt/wslg -v /mnt/wslg/.X11-unix:/tmp/.X11-unix -v /usr/lib/wsl:/usr/lib/wsl:ro --device /dev/dxg \
  -v "$FRAMES_DIR":/frames -e VIEW_OUT="$OUT_REL" \
  -v "$PWD":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 gurdy2/ros:jazzy bash -c '
set +u; source /opt/ros/jazzy/setup.bash
echo "[view] building (gurdy4_control is C++: about 1-2 min the first time)"
( cd ros2_ws && colcon build --packages-up-to gurdy4_bringup ) > /tmp/build.log 2>&1 || { tail -20 /tmp/build.log; exit 2; }
source ros2_ws/install/setup.bash
ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf joint_ctrl:=true spawn_z:=0.19 gui:=true > /tmp/launch.log 2>&1 &
timeout 120 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || { echo "no odometry"; tail -30 /tmp/launch.log; exit 2; }
sleep 8
# GUI camera: follow the robot from a low side offset (gz-sim CameraTracking services; best effort)
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \"gurdy4\"" > /dev/null 2>&1 \
  && gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req "x: 0.0, y: -0.9, z: 0.12" > /dev/null 2>&1 \
  && echo "[view] camera: following gurdy4 from the side (low)" || echo "[view] camera follow not available: use the GUI (right-click the robot -> Follow)"
echo "[view] 12 s to arrange the window / start your screen recording..."; sleep 12
( while true; do gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1000 \
    --req "data: \"/frames\"" > /dev/null 2>&1; sleep 0.25; done ) &
SHOT=$!
echo "[view] walk on its own legs (gentle25 crawl): 0.5 m forward, then 0.3 m sideways"
python3 scripts/mission_test.py --mission walk --out "$VIEW_OUT" > "$VIEW_OUT/mission.log" 2>&1
grep -E "^# |completed|walked|distance" "$VIEW_OUT/mission.log"
echo "[view] kept: $VIEW_OUT (summary.json, trace, mission.log)"
kill $SHOT 2>/dev/null
cp -n /home/ubuntu/.gz/gui/pictures/*.png /frames/ 2>/dev/null || true
echo "[view] screenshots: $(ls /frames | wc -l)  ->  scripts/make_gif.sh results/viewing_only/walk_frames docs/media/walk.gif"
echo "[view] done. Window stays open for 60 s (or: docker stop gurdy4_view)."
sleep 60'
