#!/usr/bin/env bash
CAR_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
WS_ROOT=$(dirname -- "$CAR_ROOT")
CONFIG="$CAR_ROOT/config"
MAPS="$CAR_ROOT/maps"
BAGS="$CAR_ROOT/recordings"
LOGS="$CAR_ROOT/runtime/logs"
RUN="$CAR_ROOT/runtime/run"
export F1TENTH_CAR_DIR="$CAR_ROOT"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-53}

setup_ros() {
  source /opt/ros/jazzy/setup.bash &&
    source "$WS_ROOT/install/car/local_setup.bash"
}

lock_jobs() {
  mkdir -p -- "$LOGS" "$RUN" "$BAGS" || return
  exec 9>"$CAR_ROOT/runtime/jobs.lock"
  flock -n 9 || { echo "Another car script is starting or stopping jobs." >&2; return 1; }
}

job_pid() {
  local pid
  read -r pid < "$RUN/$1.pid" &&
    [[ $pid =~ ^[1-9][0-9]*$ ]] &&
    printf '%s\n' "$pid"
}

group_running() {
  local pid=$1
  ps -eo pgid=,stat= | awk -v pid="$pid" '$1 == pid && $2 !~ /^Z/ { running=1 } END { exit !running }'
}

job_running() {
  local pid
  [[ -f $RUN/$1.pid ]] && pid=$(job_pid "$1") && group_running "$pid"
}

start_job() {
  local name=$1
  shift
  env --default-signal=INT,QUIT setsid -- "$@" </dev/null >"$LOGS/$name.log" 2>&1 9>&- &
  echo $! >"$RUN/$name.pid"
  printf 'started %s (pid %s), log: %s/%s.log\n' "$name" "$!" "$LOGS" "$name"
}

# Odometry source for bringup: wheel = vesc_to_odom publishes odom->base_link (yaw from the servo
# command); imu = vesc_to_odom's TF is off and imu_odom (wheel speed + RealSense gyro) publishes it.
# map_plan_race.sh defaults to imu; everything else keeps wheel unless ODOM=imu is exported.
ODOM=${ODOM:-wheel}

vesc_config() {  # prints the vesc config bringup should use for $ODOM
  if [[ $ODOM != imu ]]; then
    echo "$CONFIG/vesc_car.yaml"
    return
  fi
  local f="$RUN/vesc_car_imu.yaml"
  mkdir -p -- "$RUN" &&
    sed '/^vesc_to_odom_node:/,/^[^[:space:]#]/ s/^\([[:space:]]*publish_tf:[[:space:]]*\)true/\1false/' \
      "$CONFIG/vesc_car.yaml" > "$f" &&
    sed -n '/^vesc_to_odom_node:/,/^[^[:space:]#]/p' "$f" | grep -q 'publish_tf: false' &&
    echo "$f"
}

start_bringup() {
  local cfg
  cfg=$(vesc_config) || { echo "Could not write the imu-odometry vesc config." >&2; return 1; }
  start_job bringup ros2 launch f1tenth_stack bringup_launch.py \
    "vesc_config:=$cfg" "joy_config:=$CONFIG/joy_slow.yaml"
}

bringup_odom() {  # odometry mode of the running bringup: imu, wheel or none (vesc_to_odom not up)
  case "$(timeout 10 ros2 param get /vesc_to_odom_node publish_tf 2>/dev/null)" in
    *False*) echo imu ;;
    *True*) echo wheel ;;
    *) echo none ;;
  esac
}

start_imu_odom() {  # start imu_odom (publishes odom->base_link) and wait for its gyro calibration
  job_running imuodom && return 0
  start_job imuodom "$CAR_ROOT/scripts/start_imu_odom.sh" replace -p publish_rate:=100.0
  local i
  for ((i = 0; i < 60; i++)); do
    grep -q 'gyro bias calibrated' "$LOGS/imuodom.log" 2>/dev/null && return 0
    group_running "$(job_pid imuodom)" || { echo "imu_odom exited. See $LOGS/imuodom.log" >&2; return 1; }
    sleep .5
  done
  echo "imu_odom did not calibrate in 30 s (car moving?). See $LOGS/imuodom.log" >&2
  stop_job imuodom
  return 1
}

stop_job() {
  local name=$1 pid signal delay
  [[ -f $RUN/$name.pid ]] || return 0
  pid=$(job_pid "$name") || return 1
  for signal in INT TERM KILL; do
    group_running "$pid" || break
    kill "-$signal" -- "-$pid" 2>/dev/null || true
    printf 'SIG%s -> %s\n' "$signal" "$name"
    case "$signal" in
      INT) delay=20 ;;
      TERM) delay=6 ;;
      KILL) delay=4 ;;
    esac
    for ((i=0; i<delay; i++)); do
      group_running "$pid" || break
      sleep .5
    done
  done
  if group_running "$pid"; then
    echo "$name is still running (pid $pid)." >&2
    return 1
  fi
  rm -f -- "$RUN/$name.pid"
}
