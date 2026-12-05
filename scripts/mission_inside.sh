#!/usr/bin/env bash
# INSIDE the gurdy2/ros:jazzy container (called by lib_gz_test.sh).
# Args: <mission: mode_switch|claw|walk|vln|brain|landing|landing_abort|wind|vln_fetch|vlm_frames|vla_demos|vla_eval|web> <out dir>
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
elif [ "$MISSION" = "claw" ] || [ "$MISSION" = "brain" ] || [ "$MISSION" = "vln_fetch" ] || [ "$MISSION" = "vla_demos" ] || [ "$MISSION" = "vla_eval" ] || [ "$MISSION" = "web" ]; then   # the claw set-up (fetch)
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
[ "$MISSION" = "web" ] && WORLD=lab4_air_fetch              # the web UI on the real robot (flag web_gazebo)
[ "$MISSION" = "web" ] && [ "${GURDY4_WEB_CAMERA:-0}" = 1 ] && ARGS="$ARGS down_camera:=true"
[ "$MISSION" = "web" ] && [ "${GZ_GUI:-0}" = 1 ] && ARGS="$ARGS gui:=true"   # the Gazebo 3D window via WSLg (demo; start_web_robot.sh GUI=1)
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
if [ "$MISSION" = "vla_eval" ]; then
  # Grasp VLA eval (docs/vla_plan.md): both controllers, one FRESH Gazebo stack per episode (as the demos; INC-2026-12-03-14).
  # The policy server runs in its own container on the shared docker network (VLA_URL). Guard per episode (deadline / disk).
  SET=${VLA_SET:-dev}; RUNS=${VLA_RUNS:-1}; mkdir -p "$OUT/eval"
  N=$(python3 scripts/vla_eval.py --list "$SET" "$RUNS" | wc -l) || exit 2
  [ "$N" -gt 0 ] || { step "no episodes (set $SET refused?)"; python3 scripts/vla_eval.py --list "$SET" "$RUNS"; exit 2; }
  step "vla_eval: set $SET, runs $RUNS, $N episodes"
  for K in $(seq 0 $(( N - 1 ))); do
    python3 scripts/vla_eval.py --guard > "$OUT/eval/guard.log" 2>&1 || { step "guard: stop at episode $K ($(cat "$OUT/eval/guard.log"))"; break; }
    setsid ros2 launch gurdy4_bringup sim.launch.py world:=$WFILE $ARGS > "$OUT/launch_$K.log" 2>&1 &
    LPID=$!
    if timeout 90 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 && \
       ros2 run ros_gz_sim create -name box -file ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf -x 1.5 -y 0.0 -z 0.021 \
         > "$OUT/spawn_box_$K.log" 2>&1 && timeout 30 ros2 topic echo --once /box/odom nav_msgs/msg/Odometry > /dev/null 2>&1; then
      timeout 600 python3 scripts/vla_eval.py --episode "$K" "$SET" "$RUNS" --out "$OUT/eval" --world "$WORLD" > "$OUT/episode_$K.log" 2>&1
      tail -1 "$OUT/episode_$K.log"
    else
      step "episode $K: the stack did not come up: recorded as an error"
      echo "{\"k\": $K, \"outcome\": \"error\", \"detail\": \"stack did not come up\", \"controller\": \"$(python3 scripts/vla_eval.py --list "$SET" "$RUNS" | sed -n "$(( K + 1 ))p" | cut -d' ' -f4)\", \"run\": \"$(python3 scripts/vla_eval.py --list "$SET" "$RUNS" | sed -n "$(( K + 1 ))p" | cut -d' ' -f2)\", \"kind\": \"$(python3 scripts/vla_eval.py --list "$SET" "$RUNS" | sed -n "$(( K + 1 ))p" | cut -d' ' -f5)\"}" >> "$OUT/eval/tries.jsonl"
    fi
    kill -INT -"$LPID" 2>/dev/null; sleep 3; kill -KILL -"$LPID" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; sleep 2
  done
  python3 scripts/vla_eval.py --report "$OUT/eval" "$SET" "$RUNS" > /dev/null
  cp "$OUT/eval/report.md" "$OUT/summary.md" 2>/dev/null
  python3 -c "import json,sys; v=json.load(open('$OUT/eval/report.json')); json.dump({'test': 'vla_eval', 'pass': v['checks']['complete'], 'diag': v}, open('$OUT/summary.json', 'w'))"
  exit 0
fi
if [ "$MISSION" = "vla_demos" ]; then
  # Grasp VLA teacher demos: a FRESH Gazebo stack per episode (INC-2026-12-03-14: the one-session teleport reset never
  # recovered the legs after a failed re-centre; the held-out claw tries each run on a fresh stack). No rebuild per episode.
  # Each seed passes the guard first: 7 = stop (deadline / C: disk), 8 = outside the teacher envelope (skip the seed).
  mkdir -p "$OUT/episodes"; export VLA_FRESH_STACK=1
  N=${VLA_N:-10}; SEED=${VLA_SEED0:-0}; K=0; TRIES=0; STOPPED=""
  while [ "$K" -lt "$N" ] && [ "$TRIES" -lt $(( 3 * N )) ]; do
    TRIES=$(( TRIES + 1 ))
    python3 scripts/vla_record.py --guard --seed0 "$SEED" > "$OUT/guard_$SEED.log" 2>&1; G=$?
    if [ "$G" = 8 ]; then SEED=$(( SEED + 1 )); continue; fi
    if [ "$G" != 0 ]; then STOPPED=$(grep -q deadline "$OUT/guard_$SEED.log" && echo deadline || echo disk); step "guard: stop ($STOPPED)"; break; fi
    step "episode $K (seed $SEED): fresh Gazebo stack"
    setsid ros2 launch gurdy4_bringup sim.launch.py world:=$WFILE $ARGS > "$OUT/launch_$K.log" 2>&1 &
    LPID=$!
    if timeout 90 ros2 topic echo --once /gurdy4/odom nav_msgs/msg/Odometry > /dev/null 2>&1 && \
       ros2 run ros_gz_sim create -name box -file ros2_ws/src/gurdy4_bringup/worlds/box_80g.sdf -x 1.5 -y 0.0 -z 0.021 \
         > "$OUT/spawn_box_$K.log" 2>&1 && timeout 30 ros2 topic echo --once /box/odom nav_msgs/msg/Odometry > /dev/null 2>&1; then
      timeout 300 python3 scripts/vla_record.py --n 1 --seed0 "$SEED" --index0 "$K" --out "$OUT/episodes" --world "$WORLD" \
        > "$OUT/episode_$K.log" 2>&1
      K=$(( K + 1 ))
    else
      step "episode $K: the stack did not come up (no odometry / box): seed $SEED skipped"
    fi
    kill -INT -"$LPID" 2>/dev/null; sleep 3; kill -KILL -"$LPID" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; sleep 2
    SEED=$(( SEED + 1 ))
  done
  VLA_STOPPED="$STOPPED" python3 scripts/vla_record.py --summarise "$OUT/episodes" --summary "$OUT/summary.json"
  exit $?
fi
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
if [ "$MISSION" = "web" ]; then                            # flag web_gazebo: the website on THIS stack until stopped
  step "web UI on the real robot: http://localhost:${GURDY4_WEB_HOST_PORT:-8090} (port 8090 in the container)"
  if [ "${GZ_GUI:-0}" = 1 ]; then                           # GUI camera (best effort, as view_claw_mission.sh)
    sleep 5
    if [ "${GUI_VIEW:-follow}" = top ]; then               # fixed top-down view of the whole map (lab4_air x, y -2..6 m)
      gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \"\"" > /dev/null 2>&1
      # above the map centre (2, 2) at 14 m, looking straight down (pitch 90 deg) with the map's +y up on screen (yaw 90 deg)
      gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
        --req "pose: {position: {x: 2.0, y: 2.0, z: 14.0}, orientation: {w: 0.5, x: -0.5, y: 0.5, z: 0.5}}" > /dev/null 2>&1 \
        && step "GUI camera: fixed top-down view of the map" || step "GUI camera top view not available (service)"
    else
      gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \"gurdy4\"" > /dev/null 2>&1 \
        && gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req "x: -1.2, y: -1.2, z: 0.9" > /dev/null 2>&1 \
        && step "GUI camera: following gurdy4" || step "GUI camera follow not available: right-click the robot -> Follow"
    fi
  fi
  WORLD="$WORLD" OUT="$OUT" bash scripts/web_serve_inside.sh   # INC-2026-12-05-02: non-zero if the server dies / never answers
  exit $?
fi
step "running $MISSION"
python3 scripts/mission_test.py --mission "$MISSION" --out "$OUT" --world "$WORLD"
RC=$?
grep -iE "error|warn" "$OUT/launch.log" | head -40 > "$OUT/launch_warnings.txt" || true
exit $RC
