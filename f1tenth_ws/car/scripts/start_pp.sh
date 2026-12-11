#!/usr/bin/env bash
# Usage: start_pp.sh [map.yaml] [waypoints.csv] [nobag] [launch arguments...]
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
lock_jobs || exit 1
if job_running slam; then
  echo "Stop SLAM before starting AMCL." >&2
  exit 1
fi
if job_running pp; then
  echo "Pure pursuit or AMCL already running. Run stop_pp.sh pp to restart it." >&2
  exit 1
fi
setup_ros || exit 1
map=${MAP:-$MAPS/track_v2.yaml}
waypoints=${WP:-$MAPS/car_track_v2.csv}
record=1
while (($#)); do
  case "$1" in
    *.yaml) map=$(realpath -m -- "$1");;
    *.csv) waypoints=$(realpath -m -- "$1");;
    nobag) record=0;;
    *) break;;
  esac
  shift
done
[[ -f $map && -f $waypoints ]] || { echo "Missing map or waypoint file: $map / $waypoints" >&2; exit 1; }
pose=(x:=0.0 y:=0.0 yaw:=0.0)
if [[ -n ${POSE:-} ]]; then          # demo_race.sh passes the pose it found (find_pose.py)
  read -ra pose <<< "$POSE"
elif [[ -f ${map%.yaml}.start ]]; then
  read -ra pose < "${map%.yaml}.start"
fi
printf 'Map: %s\nWaypoints: %s\n' "$map" "$waypoints"
start_job pp ros2 launch ece484_racing car_pp.launch.py \
  "map:=$map" "waypoint_file:=$waypoints" "${pose[@]}" "$@"
if ((record)) && ! job_running ppbag; then
  sleep 3
  start_job ppbag ros2 bag record -o "$BAGS/${BAG_PREFIX:-}pp_$(date +%Y%m%d_%H%M%S)" \
    /scan /odom /imu_odom /imu_odom/imu /tf /tf_static /sensors/core /joy /drive /teleop /ackermann_cmd \
    /commands/motor/speed /commands/servo/position /amcl_pose /particle_cloud /pure_pursuit/lookahead \
    /scan_localizer/pose /scan_localizer/quality /rosout
fi
