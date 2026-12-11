#!/usr/bin/env bash
# DEMO STEP 2: plan the min-curvature raceline on a saved map. Uses the measured steering limits
# (car/config/steering.yaml). If the default wall margin is infeasible it retries with smaller
# margins automatically. Does not touch the car (no ROS needed).
#
# Usage: car/scripts/demo_plan.sh [NAME] [planner args, e.g. --speed 1.0 --margin 0.08]
#   NAME  default: the last map demo_map.sh saved (car/maps/LAST_MAP)
# Output: car/maps/raceline_NAME/ (NAME_raceline.csv for pp, NAME_raceline_tum.csv for rt, NAME_map.png)
source "$(dirname -- "${BASH_SOURCE[0]}")/demo_common.sh"
[[ ${1:-} == -h || ${1:-} == --help ]] && { sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'; exit 0; }
n=""
if [[ -n ${1:-} && ${1:0:1} != - ]]; then n=$1; shift; fi
name=$(map_name "$n") || exit 1
map="$MAPS/$name.yaml"; out="$MAPS/raceline_$name"
[[ -f $map ]] || die "No map $map"
[[ -x $PLANNER_PY ]] || die "Planner python $PLANNER_PY not found (raceline_planner/README.md)."
[[ -f $PLANNER/plan_raceline.py ]] || die "Planner not found in $PLANNER."
steer=()
if [[ -f $CONFIG/steering.yaml ]]; then
  read -r sl sr < <(python3 -c "import yaml,sys; d=yaml.safe_load(open(sys.argv[1])); print(d['max_left_steer'], d['max_right_steer'])" "$CONFIG/steering.yaml")
  steer=(--max-steer-left "$sl" --max-steer-right "$sr")
  echo "Steering limits (steering.yaml): left $sl rad, right $sr rad"
fi
user_margin=0
for a in "$@"; do [[ $a == --margin* ]] && user_margin=1; done
if ((user_margin)); then margins=(""); else margins=("" 0.03 0.02); fi
for m in "${margins[@]}"; do
  margs=(); [[ -n $m ]] && margs=(--margin "$m")
  say "Planning $name ${m:+(wall margin $m m)}"
  (cd "$PLANNER" && "$PLANNER_PY" plan_raceline.py --map "$map" --out "$out" "${steer[@]}" "${margs[@]}" "$@")
  rc=$?
  ((rc == 0)) && break
  ((rc == 1)) && die "Map is not a usable closed loop (wall gap / unclosed lap). Remap: demo_map.sh"
  echo "Infeasible with these limits${m:+ at margin $m}; trying a smaller margin." >&2
done
((rc == 0)) || die "No feasible line even at 2 cm wall margin. See $out/*_summary.yaml; track too tight for the car's steering."
ls "$out"
say "Raceline ready: $out"
echo "Look at $out/${name}_map.png. Next: car/scripts/demo_race.sh pp   (or rt)"
