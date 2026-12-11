#!/usr/bin/env bash
# Shared helpers for the demo_*.sh scripts (teleop map -> plan -> pp/rt). Sourced, not run.
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
SCRIPTS=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
PLANNER=${PLANNER:-$(dirname -- "$WS_ROOT")/raceline_planner}
PLANNER_PY=${PLANNER_PY:-$HOME/venvs/raceline/bin/python}
LAST="$MAPS/LAST_MAP"   # name of the last map demo_map.sh saved; default for demo_plan/demo_race

say()    { printf '\n\033[1m== %s\033[0m\n' "$*"; }
die()    { echo "ERROR: $*" >&2; exit 1; }
locked() { ( lock_jobs && "$@" ); }

# Parse odom:=imu|wheel out of "$@" into ODOM; the rest goes to ARGS.
parse_odom() {
  ODOM=imu; ARGS=()
  local a
  for a in "$@"; do
    case "$a" in
      odom:=imu|odom:=wheel) ODOM=${a#odom:=} ;;
      odom:=*) die "odom:= must be imu or wheel" ;;
      *) ARGS+=("$a") ;;
    esac
  done
}

map_name() {  # $1 = name or empty -> prints the name to use (empty -> LAST_MAP)
  local n=${1:-}
  if [[ -z $n ]]; then
    [[ -f $LAST ]] || die "No map name given and no $LAST yet (run demo_map.sh first)."
    read -r n < "$LAST"
  fi
  [[ $n =~ ^[[:alnum:]][[:alnum:]_-]*$ ]] || die "Bad map name '$n'."
  printf '%s\n' "$n"
}

wait_topic() {  # topic, seconds
  local i
  for ((i = 0; i < $2; i++)); do
    timeout 5 ros2 topic list 2>/dev/null | grep -qx "$1" && return 0
    sleep 1
  done
  return 1
}

stop_leftovers() {  # anything that drives or maps; bringup/imu_odom are kept
  local j
  for j in "$@"; do
    if job_running "$j"; then
      echo "Stopping leftover $j."
      locked stop_job "$j" || die "Could not stop $j; run demo_stop.sh."
    fi
  done
}

ensure_bringup() {  # bringup running in $ODOM mode, imu_odom calibrated (imu mode). Car must be still.
  local mode
  if job_running bringup; then
    mode=$(bringup_odom)
    if [[ $mode != "$ODOM" ]]; then
      echo "Running bringup uses '$mode' odometry; restarting it for '$ODOM' (car will NOT move)."
      locked stop_job imuodom && locked stop_job bringup || die "Could not stop bringup (demo_stop.sh)."
    else
      echo "Reusing running bringup ($mode odometry)."
    fi
  elif [[ $(bringup_odom) != none ]]; then
    die "A bringup not started by the car scripts is running (by hand?). Stop it first."
  fi
  if ! job_running bringup; then
    locked start_bringup || exit 1
    sleep 8
    job_running bringup || die "bringup exited. See $LOGS/bringup.log"
  fi
  wait_topic /scan 30 || die "No /scan after 30 s. See $LOGS/bringup.log (lidar ethernet/power?)"
  if [[ $ODOM == imu ]]; then
    if job_running imuodom; then
      echo "Reusing imu_odom (already calibrated)."
    else
      echo "Starting imu_odom: keep the car STILL (~5 s gyro calibration)."
      locked start_imu_odom || die "imu_odom failed (RealSense USB plugged in? car still?). Or rerun with odom:=wheel."
      grep 'gyro bias calibrated' "$LOGS/imuodom.log" | tail -1
    fi
  elif job_running imuodom; then
    locked stop_job imuodom   # never two odom->base_link publishers
  fi
}

slam_pose() {  # "x:=X y:=Y yaw:=YAW" of base_link in map (SLAM or localizer must be running), or nothing
  timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | awk '
    /Translation:/ { gsub(/[\[\],]/, " "); x = $(NF-2); y = $(NF-1) }
    /in RPY \(radian\)/ { gsub(/[\[\],]/, " "); yaw = $NF; if (x != "") { printf "x:=%s y:=%s yaw:=%s\n", x, y, yaw; exit } }'
}
