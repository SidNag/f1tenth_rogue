#!/usr/bin/env bash
# One command: autonomous mapping lap -> min-curvature raceline -> pure pursuit or raceline tracker.
# Pauses for Enter between the steps. Every controller only moves the car while RB is held.
#
# Usage: car/scripts/map_plan_race.sh pp|rt [NAME] [--from map|plan|drive] [launch args ...]
#   pp | rt         controller for the last step: pure pursuit (start_pp.sh) or raceline tracker (start_rt.sh)
#   NAME            map name, default track_YYYYmmdd_HHMMSS (files go to car/maps/NAME.*)
#   --from plan     skip mapping, plan on the existing car/maps/NAME.yaml (bringup is started if needed)
#   --from drive    skip mapping and planning, drive the existing car/maps/raceline_NAME/ line
#   odom:=wheel     use the old wheel/servo odometry (vesc_to_odom) instead of imu_odom (wheel speed +
#                   RealSense gyro heading, the default since 12-07)
#   launch args     passed to the controller, e.g. speed:=0.8  speed_scale:=0.8  k_cte:=1.5
# Examples:
#   car/scripts/map_plan_race.sh rt
#   car/scripts/map_plan_race.sh pp hall_1205 speed:=0.8
#   car/scripts/map_plan_race.sh rt hall_1205 --from plan
#   car/scripts/map_plan_race.sh rt odom:=wheel
#
# Odometry (odom:=imu, default): bringup starts with vesc_to_odom's TF off (generated
#   runtime/run/vesc_car_imu.yaml) and imu_odom publishes odom->base_link. The car must stand still
#   for ~2 s while imu_odom calibrates the gyro. A running bringup in the other mode is restarted.
# Steps
#   1 map    bringup + imu_odom + bag + slam_toolbox (start_mapping.sh), then rogue_mapping_car mapping_controller
#            (corridor mode, drives /drive). Release RB once, then HOLD RB to drive the lap. Press Enter
#            when the lap is closed; the controller is stopped, the map saved (save_map.sh NAME) and the
#            car's final SLAM pose remembered; slam + bag stop, bringup keeps running.
#   2 plan   raceline_planner/plan_raceline.py --map car/maps/NAME.yaml (start pose 0,0,0 = where mapping
#            started, which also sets the driving direction).
#   3 drive  writes car/maps/NAME.start (AMCL initial pose) and runs start_pp.sh / start_rt.sh on the new
#            line. Hold RB to drive. Stop with stop_pp.sh / stop_rt.sh.
# Ctrl-C at any point stops everything this run started (controllers, bags, SLAM, and bringup if this
# run started it). Rerunning cleans up leftovers from an interrupted run and reuses a running bringup.
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
SCRIPTS=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
PLANNER=${PLANNER:-$(dirname -- "$WS_ROOT")/raceline_planner}
PLANNER_PY=${PLANNER_PY:-$HOME/venvs/raceline/bin/python}

usage() { sed -n '2,21p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-1}"; }
ctrl=${1:-}
case "$ctrl" in pp|rt) shift;; -h|--help) usage 0;; *) usage 1;; esac
name="track_$(date +%Y%m%d_%H%M%S)"
if [[ ${1:-} =~ ^[[:alnum:]][[:alnum:]_-]*$ ]]; then name=$1; shift; fi
from=map
if [[ ${1:-} == --from ]]; then from=${2:-}; shift 2 || usage 1; fi
case "$from" in map|plan|drive) ;; *) usage 1;; esac
ODOM=imu
launch_args=()
for a in "$@"; do
  case "$a" in
    odom:=imu|odom:=wheel) ODOM=${a#odom:=} ;;
    odom:=*) echo "odom:= must be imu or wheel" >&2; exit 1 ;;
    *) launch_args+=("$a") ;;
  esac
done
map="$MAPS/$name.yaml"
out="$MAPS/raceline_$name"

say()   { printf '\n\033[1m== %s\033[0m\n' "$*"; }
pause() { printf '\n\033[1m>> %s\033[0m ' "$*"; read -r REPLY || exit 1; }
locked() { ( lock_jobs && "$@" ); }   # run a common.sh job function under the job lock

started=()   # jobs this run started, stopped in reverse order on Ctrl-C
stop_started() {
  local i
  for ((i = ${#started[@]} - 1; i >= 0; i--)); do locked stop_job "${started[i]}"; done
  started=()
}
forget() {  # drop a job from started[] after stopping it ourselves
  local keep=() j
  for j in "${started[@]}"; do [[ $j == "$1" ]] || keep+=("$j"); done
  started=("${keep[@]}")
}
cleanup() {
  trap '' INT TERM
  echo; echo "Interrupted: stopping everything this run started (${started[*]:-nothing})."
  stop_started
  exit 130
}
trap cleanup INT TERM

setup_ros || exit 1
# Leftovers from an earlier run that was interrupted: controllers and SLAM must not run twice.
# Bringup (teleop/VESC/lidar) is reused if it is already up.
for j in mapping_auto pp ppbag rt rtbag slam bag; do
  if job_running "$j"; then
    echo "Stopping leftover $j from an earlier run."
    locked stop_job "$j" || { echo "Could not stop $j; stop it by hand." >&2; exit 1; }
  fi
done
[[ -x $PLANNER_PY ]] || { echo "Planner python $PLANNER_PY not found (see raceline_planner/README.md)." >&2; exit 1; }
[[ -f $PLANNER/plan_raceline.py ]] || { echo "Planner not found in $PLANNER." >&2; exit 1; }
if [[ $from == map && -e $map ]]; then echo "$map already exists; pick another NAME." >&2; exit 1; fi
if [[ $from != map && ! -f $map ]]; then echo "No map $map for --from $from." >&2; exit 1; fi
echo "Controller: $ctrl   Map: $map   Raceline dir: $out   Start at step: $from   Odometry: $ODOM"

wait_topic() {  # topic, seconds
  for ((i = 0; i < $2; i++)); do
    timeout 5 ros2 topic list 2>/dev/null | grep -qx "$1" && return 0
    sleep 1
  done
  return 1
}

ensure_bringup() {  # bringup running with $ODOM odometry, and (imu) imu_odom calibrated
  local mode
  if job_running bringup; then
    mode=$(bringup_odom)
    if [[ $mode == "$ODOM" ]]; then
      echo "Reusing the bringup that is already running ($mode odometry)."
    else
      echo "The running bringup uses $mode odometry; this run uses $ODOM."
      pause "Press Enter to restart bringup (car will NOT move)"
      locked stop_job imuodom && locked stop_job bringup ||
        { echo "Could not stop bringup; stop it with stop_mapping.sh bringup." >&2; exit 1; }
      forget imuodom; forget bringup
    fi
  elif [[ $(bringup_odom) != none ]]; then
    echo "vesc_to_odom is running but not from the car scripts (started by hand?). Stop that bringup first." >&2
    exit 1
  fi
  if ! job_running bringup; then
    locked start_bringup || exit 1
    started+=(bringup)
    sleep 8
    job_running bringup || { echo "bringup exited. See $LOGS/bringup.log" >&2; cleanup; }
  fi
  wait_topic /scan 30 || { echo "No /scan after 30 s. See $LOGS/bringup.log" >&2; cleanup; }
  if [[ $ODOM == imu ]]; then
    if job_running imuodom; then
      echo "Reusing imu_odom (already calibrated)."
    else
      echo "Starting imu_odom: keep the car STILL until it reports the gyro calibrated (~5 s)."
      locked start_imu_odom || cleanup
      started+=(imuodom)
      grep 'gyro bias calibrated' "$LOGS/imuodom.log" | tail -1
    fi
  elif job_running imuodom; then
    locked stop_job imuodom; forget imuodom   # never two odom->base_link publishers
  fi
}

slam_pose() {  # prints "x:=X y:=Y yaw:=YAW" of base_link in map, or nothing
  timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | awk '
    /Translation:/ { gsub(/[\[\],]/, " "); x = $(NF-2); y = $(NF-1) }
    /in RPY \(radian\)/ { gsub(/[\[\],]/, " "); yaw = $NF; if (x != "") { printf "x:=%s y:=%s yaw:=%s\n", x, y, yaw; exit } }'
}

# ------------------------------------------------------------------ 1: mapping lap
end_pose=""
if [[ $from == map ]]; then
  say "Step 1/3: mapping lap"
  echo "Put the car at the start line, pointing in the driving direction. That pose becomes the map origin"
  echo "and sets the raceline's direction."
  pause "Press Enter to start bringup + SLAM (car will NOT move yet; keep it still)"
  ensure_bringup
  # same bag and SLAM as start_mapping.sh
  locked start_job bag ros2 bag record -o "$BAGS/map_$(date +%Y%m%d_%H%M%S)" \
    /scan /odom /imu_odom /imu_odom/imu /tf /tf_static /sensors/core /joy \
    /drive /ackermann_cmd /commands/motor/speed /rosout /map /commands/servo/position
  started+=(bag)
  locked start_job slam ros2 launch slam_toolbox online_async_launch.py \
    "slam_params_file:=$CONFIG/slam_car.yaml" use_sim_time:=false
  started+=(slam)
  wait_topic /map 30 || { echo "No /map after 30 s. See $LOGS/slam.log" >&2; cleanup; }
  locked start_job mapping_auto ros2 run rogue_mapping_car mapping_controller --ros-args \
    -p base_frame:=base_link -p use_sim_time:=false -p shadow_mode:=false -p wall_follow_side:=corridor \
    -p "steering_file:=$CONFIG/steering.yaml"
  started+=(mapping_auto)
  sleep 2
  job_running mapping_auto || { echo "mapping_controller exited. See $LOGS/mapping_auto.log" >&2; cleanup; }
  echo
  echo "Mapping controller is live. Release RB once, then HOLD RB to drive. Release RB = stop, LB = manual."
  echo "Drive one full lap and a little past the start so SLAM closes the loop. Log: $LOGS/mapping_auto.log"
  pause "Release RB, then press Enter when the lap is done to stop the controller and save the map"
  locked stop_job mapping_auto; forget mapping_auto
  end_pose=$(slam_pose)
  echo "Car's final SLAM pose: ${end_pose:-unknown}"
  "$SCRIPTS/save_map.sh" "$name" || { echo "Saving the map failed; SLAM is still running." >&2; exit 1; }
  [[ -f $map ]] || { echo "Map file $map was not written." >&2; exit 1; }
  locked stop_job slam; forget slam
  locked stop_job bag; forget bag
  echo "Saved $map (bringup and odometry still running)."
fi

# ------------------------------------------------------------------ 2: plan
if [[ $from != drive ]]; then
  say "Step 2/3: plan the min-curvature raceline"
  pause "Press Enter to plan on $map"
  steer_args=()
  if [[ -f $CONFIG/steering.yaml ]]; then   # measured steering limits (steer_calibrate)
    read -r sl sr < <(python3 -c "import yaml,sys; d=yaml.safe_load(open(sys.argv[1])); print(d['max_left_steer'], d['max_right_steer'])" "$CONFIG/steering.yaml")
    steer_args=(--max-steer-left "$sl" --max-steer-right "$sr")
    echo "Steering limits from $CONFIG/steering.yaml: left $sl rad, right $sr rad"
  fi
  (cd "$PLANNER" && "$PLANNER_PY" plan_raceline.py --map "$map" --out "$out" "${steer_args[@]}")
  rc=$?
  if ((rc != 0)); then
    echo >&2
    ((rc == 2)) && echo "Planner: no drivable line within the steering/margin limits (see $out/*_summary.yaml)." >&2
    ((rc == 1)) && echo "Planner: the map is not a usable closed loop (wall gaps or an unclosed lap)." >&2
    echo "Nothing was driven. Steering is already at the servo limits, so the usual fix is a smaller wall" >&2
    echo "margin (default 0.05 m; 0.03 m is the mapping controller's narrow fallback), e.g." >&2
    echo "  cd $PLANNER && $PLANNER_PY plan_raceline.py --map $map --out $out --margin 0.03" >&2
    echo "If it is a wall-gap/closed-loop failure (exit 1), the map needs a cleaner mapping lap instead." >&2
    echo "then: $0 $ctrl $name --from drive" >&2
    echo "Bringup is left running for that." >&2
    exit 1
  fi
fi

# ------------------------------------------------------------------ 3: drive
say "Step 3/3: drive the raceline with $ctrl"
csv_pp="$out/${name}_raceline.csv"
csv_rt="$out/${name}_raceline_tum.csv"
csv=$([[ $ctrl == pp ]] && echo "$csv_pp" || echo "$csv_rt")
[[ -f $csv ]] || { echo "Raceline $csv not found." >&2; exit 1; }
echo "Raceline: $csv   (plots: $out/${name}_map.png)"
echo "Localization needs to know where the car is now:"
echo "  Enter = the car is still where the mapping lap ended (${end_pose:-unknown: only known right after mapping})"
echo "  s     = the car is back at the mapping start line, same heading (x:=0.0 y:=0.0 yaw:=0.0)"
pause "Press Enter or s, then Enter to start localization + $ctrl (car only moves while RB is held)"
if [[ ${REPLY,,} == s || -z $end_pose ]]; then
  [[ -z $end_pose && ${REPLY,,} != s ]] && echo "End pose unknown; using the start line (0, 0, 0)."
  pose="x:=0.0 y:=0.0 yaw:=0.0"
else
  pose=$end_pose
fi
echo "$pose" > "${map%.yaml}.start"
echo "Initial pose: $pose (saved to ${map%.yaml}.start)"
ensure_bringup
"$SCRIPTS/start_$ctrl.sh" "$map" "$csv" "${launch_args[@]}" || cleanup
started+=("$ctrl" "${ctrl}bag")
echo
echo "Running. Check RViz/Foxglove that the scan lines up with the map, then HOLD RB to drive."
echo "Log: $LOGS/$ctrl.log   Stop: Ctrl-C here (stops ${started[*]})"
tail -n +1 -f "$LOGS/$ctrl.log"
