#!/usr/bin/env bash
# DEMO STEP 3: drive the planned raceline with pure pursuit (pp) or the raceline tracker (rt).
# Ensures bringup + imu_odom, finds where the car is on the map, starts localizer + controller +
# a bag, then shows the log. HOLD RB to drive (release = stop, LB = manual override).
# Ctrl-C stops the controller and its bag (bringup keeps running, so the next run starts fast).
#
# Usage: car/scripts/demo_race.sh pp|rt [NAME] [at:=auto|start|end] [odom:=wheel] [launch args]
#   NAME       default: last map from demo_map.sh (car/maps/LAST_MAP)
#   at:=auto   (default) search the whole map for the car's pose from the lidar (find_pose.py);
#              asks before using a poor or ambiguous match
#   at:=start  car is on the mapping start line, same heading (0, 0, 0)
#   at:=end    car has not moved since demo_map.sh ended
#   launch args e.g. pp: speed:=0.8   rt: speed_scale:=0.6   (bag name tag: tag:=fast1)
source "$(dirname -- "${BASH_SOURCE[0]}")/demo_common.sh"
usage() { sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-1}"; }
ctrl=${1:-}
case "$ctrl" in pp|rt) shift;; -h|--help) usage 0;; *) usage 1;; esac
n=""
if [[ ${1:-} =~ ^[[:alnum:]][[:alnum:]_-]*$ ]]; then n=$1; shift; fi
name=$(map_name "$n") || exit 1
at=auto; tag=""; rest=()
for a in "$@"; do
  case "$a" in
    at:=auto|at:=start|at:=end) at=${a#at:=} ;;
    at:=*) die "at:= must be auto, start or end" ;;
    tag:=*) tag=${a#tag:=}; [[ $tag =~ ^[[:alnum:]_-]+$ ]] || die "bad tag" ;;
    *) rest+=("$a") ;;
  esac
done
parse_odom "${rest[@]}"
map="$MAPS/$name.yaml"; out="$MAPS/raceline_$name"
csv=$([[ $ctrl == pp ]] && echo "$out/${name}_raceline.csv" || echo "$out/${name}_raceline_tum.csv")
[[ -f $map ]] || die "No map $map"
[[ -f $csv ]] || die "No raceline $csv. Run: car/scripts/demo_plan.sh $name"
setup_ros || exit 1
stop_leftovers mapping_auto pp ppbag rt rtbag slam bag

say "$ctrl on $name  (odometry: $ODOM, start pose: $at)"
echo "Car on the track, pointing roughly the driving direction, NOT moving."
ensure_bringup

hint=(0 0 0)
case "$at" in
  start) pose="x:=0.0 y:=0.0 yaw:=0.0" ;;
  end)   [[ -f $MAPS/$name.end ]] || die "No $MAPS/$name.end (end pose only exists right after demo_map.sh)."
         read -r pose < "$MAPS/$name.end" ;;
  auto)
    echo "Finding the car on the map from the lidar..."
    pose=$(python3 "$SCRIPTS/find_pose.py" "$map" --hint "${hint[@]}"); rc=$?
    ((rc == 1)) && die "find_pose failed (see above)."
    echo "Found: $pose"
    if ((rc == 3)); then
      printf '\n\033[1m>> Match is uncertain (see above). Enter = use it anyway, s = car is on the start line, Ctrl-C = abort\033[0m '
      read -r REPLY || exit 1
      [[ ${REPLY,,} == s ]] && pose="x:=0.0 y:=0.0 yaw:=0.0"
    fi ;;
esac
echo "Initial pose: $pose"

prefix="${name}_${tag:+${tag}_}"
POSE=$pose BAG_PREFIX=$prefix "$SCRIPTS/start_$ctrl.sh" "$map" "$csv" "${ARGS[@]}" || die "start_$ctrl.sh failed"
trap 'trap "" INT TERM; echo; echo "Stopping $ctrl + bag (bringup keeps running)."; locked stop_job $ctrl; locked stop_job ${ctrl}bag; exit 0' INT TERM
sleep 6
q=$(timeout 5 ros2 topic echo --once /scan_localizer/quality 2>/dev/null | awk '/^- /{print $2; exit}')
if [[ -n $q ]]; then
  echo "Localizer fit: mean wall distance $q m (good < 0.05)."
  awk -v q="$q" 'BEGIN{exit !(q > 0.05)}' && echo "WARNING: poor localization fit. Check RViz before holding RB, or Ctrl-C and rerun with at:=start." >&2
else
  echo "No /scan_localizer/quality yet; check $LOGS/$ctrl.log" >&2
fi
echo
echo "READY. Hold RB to drive (release = stop, LB = manual). Ctrl-C here stops $ctrl + its bag."
tail -n 20 -f "$LOGS/$ctrl.log"
