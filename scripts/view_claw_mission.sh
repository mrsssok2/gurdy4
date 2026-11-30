#!/usr/bin/env bash
# VIEWING ONLY (not scored): the claw mission in the Gazebo GUI (WSLg) at normal speed, with the GUI camera following
# the robot from a low side offset (leg height, so the claw and the legs are visible under the rotors).
#   fly to the box -> land over it -> crouch -> re-centre -> lower to the palm -> grab (coupled fingers) -> take off ->
#   fly home -> land -> release -> stand. Same flags as scripts/claw_mission_test.sh (palm stop follows config/flags.yaml).
# Image gurdy2/ros:jazzy used read-only (docker run --rm). The mission's summary + trace are KEPT in $OUT_DIR
# (default results/viewing_only/claw_<UTC stamp>, gitignored; they used to go to /tmp in the container and were lost
# when a viewing run failed: INC-2026-11-30-01). GUI screenshots (~4 per second) go to $FRAMES_DIR (default
# results/viewing_only/claw_frames) for the GIF:  scripts/make_gif.sh <frames dir> docs/media/claw_mission.gif
#   scripts/view_claw_mission.sh        |   DRY=1: the offline dry run into $OUT_DIR only (no lock, no Docker, no GUI)
#   close early: docker stop gurdy4_view
set -euo pipefail
cd "$(dirname "$0")/.."
OUT_REL="${OUT_DIR:-results/viewing_only/claw_$(date -u +%Y%m%d_%H%M%S)}"
mkdir -p "$OUT_REL"
if [ "${DRY:-0}" = "1" ]; then                 # honoured BEFORE the lock, Docker or the frames dir
  PY="${PY:-$HOME/projects/.venv-gurdy3/bin/python}"; [ -x "$PY" ] || PY=".venv/bin/python"
  echo "[view] DRY=1: offline dry run of the viewing mission -> $OUT_REL (no lock, no Docker, no GUI)"
  GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre" "$PY" scripts/mission_test.py --mission claw --offline \
    --out "$OUT_REL" > "$OUT_REL/run.log" 2>&1; rc=$?
  grep -E "^# " "$OUT_REL/run.log" | head -1; echo "[view] kept: $(ls "$OUT_REL" | tr '\n' ' ')"; exit $rc
fi
FRAMES_DIR="${FRAMES_DIR:-$PWD/results/viewing_only/claw_frames}"
rm -rf "$FRAMES_DIR"; mkdir -p "$FRAMES_DIR"
AVAIL=$(free -m | awk '/^Mem:/ {print $7}')
[ "$AVAIL" -ge 1500 ] || { echo "REFUSED: ${AVAIL} MB available (< 1500)"; exit 3; }
source "$(dirname "$0")/lib_gpu_lock.sh"
gurdy4_gpu_lock view_claw_mission # shared GPU lock for the whole viewing run (waits)
docker run --rm --init --name gurdy4_view --memory 5g \
  -e DISPLAY="${DISPLAY:-:0}" -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER="${GZ_GALLIUM_DRIVER:-d3d12}" \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${GPU_ADAPTER:-NVIDIA}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=47 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=gurdy4_view \
  -e GURDY4_RUN_FLAGS="leg_step_sequence claw_coupled claw_recentre" \
  -v /mnt/wslg:/mnt/wslg -v /mnt/wslg/.X11-unix:/tmp/.X11-unix -v /usr/lib/wsl:/usr/lib/wsl:ro --device /dev/dxg \
  -v "$FRAMES_DIR":/frames -e VIEW_OUT="$OUT_REL" \
  -v "$PWD":/home/ubuntu/gurdy4 -w /home/ubuntu/gurdy4 gurdy2/ros:jazzy bash -c '
set +u; source /opt/ros/jazzy/setup.bash
echo "[view] building (gurdy4_control is C++: about 1-2 min the first time)"
( cd ros2_ws && colcon build --packages-up-to gurdy4_bringup ) > /tmp/build.log 2>&1 || { tail -20 /tmp/build.log; exit 2; }
source ros2_ws/install/setup.bash
PALM=$(python3 -c "import yaml; print(str(yaml.safe_load(open(\"config/flags.yaml\")).get(\"claw_palm_stop\", False)).lower())")
echo "[view] palm stop: $PALM (36 mm fingers in Gazebo when true)"
ros2 launch gurdy4_bringup sim.launch.py world:=empty.sdf joint_ctrl:=true claw_coupled:=true claw_palm_stop:=$PALM pad_contacts:=true spawn_z:=0.19 gui:=true > /tmp/launch.log 2>&1 &
timeout 120 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || { echo "no odometry"; tail -30 /tmp/launch.log; exit 2; }
ros2 run ros_gz_sim create -name box -file ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf -x 1.5 -y 0 -z 0.021 > /tmp/box.log 2>&1
timeout 30 ros2 topic echo --once /box/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || echo "[view] warning: no /box/odom"
sleep 8
# GUI camera: follow the robot from a low side offset (gz-sim CameraTracking services; best effort)
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \"gurdy4\"" > /dev/null 2>&1 \
  && gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req "x: 0.0, y: -0.9, z: 0.12" > /dev/null 2>&1 \
  && echo "[view] camera: following gurdy4 from the side (low)" || echo "[view] camera follow not available: use the GUI (right-click the robot -> Follow)"
echo "[view] 12 s to arrange the window / start your screen recording..."; sleep 12
# screenshots for the GIF (~4/s) while the mission runs
( while true; do gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1000 \
    --req "data: \"/frames\"" > /dev/null 2>&1; sleep 0.25; done ) &
SHOT=$!
echo "[view] claw mission: fly to the box, land over it, grab, fly home, land, release, stand"
python3 scripts/mission_test.py --mission claw --out "$VIEW_OUT" > "$VIEW_OUT/mission.log" 2>&1
grep -E "^# |completed|delivered|secured" "$VIEW_OUT/mission.log"
echo "[view] kept: $VIEW_OUT (summary.json, trace_claw.csv, mission.log)"
kill $SHOT 2>/dev/null
cp -n /home/ubuntu/.gz/gui/pictures/*.png /frames/ 2>/dev/null || true
echo "[view] screenshots: $(ls /frames | wc -l)"
echo "[view] done. Window stays open for 60 s (or: docker stop gurdy4_view)."
sleep 60'
