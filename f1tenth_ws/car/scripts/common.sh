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

start_bringup() {
  start_job bringup ros2 launch f1tenth_stack bringup_launch.py \
    "vesc_config:=$CONFIG/vesc_car.yaml" "joy_config:=$CONFIG/joy_slow.yaml"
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
