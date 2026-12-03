#!/usr/bin/env bash
# INSIDE the gurdy2/ros:jazzy container (called by lib_gz_test.sh).
# Args: <mission: mode_switch|claw|walk|vln|brain|landing|landing_abort|wind|vln_fetch|vlm_frames|vla_demos> <out dir>
set -uo pipefail
MISSION="$1"; OUT="$2"
cd /home/ubuntu/gurdy4
set +u; source /opt/ros/jazzy/setup.bash; set -u     # ROS setup files use unset variables (fails under set -u)
step() { echo "[inside $(date +%H:%M:%S)] $*"; }
step "colcon build -> $OUT/build.log"
( cd ros2_ws && colcon build --packages-up-to gurdy4_bringup ) > "$OUT/build.log" 2>&1 \
  || { step "BUILD FAILED:"; tail -30 "$OUT/build.log"; exit 2; }
set +u; source ros2_ws/install/setup.bash; set -u
if [ "$MISSION" = "walk" ]; then
  ARGS="joint_ctrl:=true spawn_z:=0.19"                  # the robot's own legs (scripted crawl, flag gentle_crawl)
elif [ "$MISSION" = "claw" ] || [ "$MISSION" = "brain" ] || [ "$MISSION" = "vln_fetch" ] || [ "$MISSION" = "vla_demos" ]; then   # the claw set-up (fetch)
  ARGS="joint_ctrl:=true spawn_z:=0.19 pad_contacts:=true"   # pad contact sensors: logging only (INC-2026-11-29-09)
  case " ${GURDY4_RUN_FLAGS:-} " in *" claw_coupled "*) ARGS="$ARGS claw_coupled:=true";; esac
  case " ${GURDY4_RUN_FLAGS:-} " in *" belly_camera "*) ARGS="$ARGS down_camera:=true";; esac
  # the palm stop follows the EFFECTIVE flag (config/flags.yaml, on by default since 2026-11-29, or this run's flags):
  # the Gazebo fingers must match what the mission logic assumes (36 mm), never 60 mm under palm-stop logic
  PALM=$(python3 -c "import yaml; print(str(yaml.safe_load(open('config/flags.yaml')).get('claw_palm_stop', False)).lower())")
  case " ${GURDY4_RUN_FLAGS:-} " in *" claw_palm_stop "*) PALM=true;; esac
  [ "$PALM" = true ] && ARGS="$ARGS claw_palm_stop:=true"
else ARGS="rigid_legs:=land joint_ctrl:=false spawn_z:=0.18"; fi
# the VLM landing check (flag vlm_landing_check) needs the belly camera on any mission
case " ${GURDY4_RUN_FLAGS:-} " in *" vlm_landing_check "*) ARGS="$ARGS down_camera:=true";; esac
case " ${GURDY4_RUN_FLAGS:-} " in *" vla_grasp "*) ARGS="$ARGS down_camera:=true";; esac      # VLA demos record the belly camera
WORLD=empty
# VLN dev run: the lab4_air rooms / doors / landmarks. VLN_WORLD=empty: the same plan on the lab4_air MAP, but Gazebo
# without walls (flight / landing / teleport plumbing first; no wall-contact check)
[ "$MISSION" = "vln" ] && WORLD="${VLN_WORLD:-lab4_air}"
[ "$MISSION" = "brain" ] && WORLD=lab4_air_fetch            # box_fetch is in the world file (own /box/odom)
[ "$MISSION" = "landing" ] && WORLD=lab4_air_landing        # lab4_air + hazards NOT in the map (mission_tests.yaml)
[ "$MISSION" = "vlm_frames" ] && WORLD=lab4_air_frames      # held-out VLM frames (mission_tests.yaml vlm_frames_heldout)
[ "$MISSION" = "vln_fetch" ] && WORLD=lab4_air_fetch        # box_fetch is in the world file
[ "$MISSION" = "wind" ] && WORLD=empty_wind                 # empty + ApplyLinkWrench (the force is published below)
case "$WORLD" in empty|empty_wind|lab4_air|lab4_air_fetch|lab4_air_landing|lab4_air_frames) ;; *) step "unknown world $WORLD"; exit 2;; esac
# our worlds by their installed path (INC-2026-12-01-02: a bare "lab4_air.sdf" is not on GZ_SIM_RESOURCE_PATH, gz exits 255
# "Unable to find or download file"); empty.sdf is gz's own. The SDF <world name> equals the file name (set_pose service).
WFILE=empty.sdf
[ "$WORLD" != empty ] && WFILE="$(ros2 pkg prefix gurdy4_bringup)/share/gurdy4_bringup/worlds/$WORLD.sdf"
[ -f "$WFILE" ] || [ "$WORLD" = empty ] || { step "WORLD FILE MISSING: $WFILE"; exit 2; }
step "launch headless Gazebo ($WFILE) $ARGS -> $OUT/launch.log"
setsid ros2 launch gurdy4_bringup sim.launch.py world:=$WFILE $ARGS > "$OUT/launch.log" 2>&1 &
LPID=$!
cleanup() { step "shutting down"; kill -INT -"$LPID" 2>/dev/null; sleep 3; kill -KILL -"$LPID" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; true; }
trap cleanup EXIT
if ! timeout 90 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1; then
  step "NO ODOMETRY:"; tail -40 "$OUT/launch.log"; ros2 topic list > "$OUT/topics.txt" 2>&1; exit 2
fi
if [ "$MISSION" = "claw" ] || [ "$MISSION" = "vla_demos" ]; then
  read BX BY < <(python3 -c "import sys; sys.path.insert(0, 'ros2_ws/src/gurdy4_flight'); from gurdy4_flight.mission_runs import load_tests; o = load_tests()['claw_mission']['object']; print(o['x'], o['y'])")
  step "spawn the 80 g box at ($BX, $BY)"
  ros2 run ros_gz_sim create -name box -file ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf -x "$BX" -y "$BY" -z 0.021 \
    > "$OUT/spawn_box.log" 2>&1 || { step "BOX SPAWN FAILED"; cat "$OUT/spawn_box.log"; exit 2; }
  timeout 30 ros2 topic echo --once /box/odom nav_msgs/msg/Odometry > /dev/null 2>&1 || { step "NO /box/odom"; exit 2; }
fi
if [ "$MISSION" = "wind" ]; then                           # mission_tests.yaml wind_hold_dev force_n, after the spawn
  read FX FY FZ < <(python3 -c "import sys; sys.path.insert(0, 'ros2_ws/src/gurdy4_flight'); from gurdy4_flight.mission_runs import load_tests; print(*load_tests()['wind_hold_dev']['force_n'])")
  step "persistent wind force ($FX, $FY, $FZ) N on gurdy4::base_link"
  gz topic -t /world/empty_wind/wrench/persistent -m gz.msgs.EntityWrench \
    -p "entity: {name: \"gurdy4::base_link\", type: LINK}, wrench: {force: {x: $FX, y: $FY, z: $FZ}}" \
    > "$OUT/wind_force.log" 2>&1 || { step "WIND FORCE PUBLISH FAILED"; cat "$OUT/wind_force.log"; exit 2; }
fi
ros2 topic list > "$OUT/topics.txt" 2>&1
step "running $MISSION"
python3 scripts/mission_test.py --mission "$MISSION" --out "$OUT" --world "$WORLD"
RC=$?
grep -iE "error|warn" "$OUT/launch.log" | head -40 > "$OUT/launch_warnings.txt" || true
exit $RC
