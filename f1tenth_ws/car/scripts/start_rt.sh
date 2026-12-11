#!/usr/bin/env bash
# Raceline tracker (curvature feedforward + feedback) with AMCL. Same pattern as start_pp.sh.
# Usage: start_rt.sh [map.yaml] [raceline.csv] [nobag] [launch arguments...]
#   raceline.csv  default: ../raceline_planner/examples/track_v2/track_v2_raceline_tum.csv
#   launch args   e.g. speed_scale:=0.8  use_csv_speed:=false speed:=0.8  k_cte:=1.5  rt:=false
# Hold RB to drive; release = stop. LB = manual override. Stop: stop_rt.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
lock_jobs || exit 1
if job_running slam; then
  echo "Stop SLAM before starting AMCL." >&2
  exit 1
fi
if job_running pp; then
  echo "Pure pursuit/AMCL is running. Run stop_pp.sh pp first (both publish /drive)." >&2
  exit 1
fi
if job_running rt; then
  echo "Raceline tracker or AMCL already running. Run stop_rt.sh rt to restart it." >&2
  exit 1
fi
setup_ros || exit 1
map=${MAP:-$MAPS/track_v2.yaml}
waypoints=${WP:-$(dirname -- "$WS_ROOT")/raceline_planner/examples/track_v2/track_v2_raceline_tum.csv}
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
printf 'Map: %s\nRaceline: %s\n' "$map" "$waypoints"
start_job rt ros2 launch raceline_tracker car_rt.launch.py \
  "map:=$map" "waypoint_file:=$waypoints" "${pose[@]}" "$@"
if ((record)) && ! job_running rtbag; then
  sleep 3
  start_job rtbag ros2 bag record -o "$BAGS/${BAG_PREFIX:-}rt_$(date +%Y%m%d_%H%M%S)" \
    /scan /odom /imu_odom /imu_odom/imu /tf /tf_static /sensors/core /joy /drive /teleop /ackermann_cmd \
    /commands/motor/speed /commands/servo/position /amcl_pose /particle_cloud /scan_localizer/pose /scan_localizer/quality \
    /raceline_tracker/ref /raceline_tracker/debug
fi
echo "Check: tail -f $LOGS/rt.log   (want: 'Loaded N waypoints', amcl 'Setting pose', 'Managed nodes are active')"
