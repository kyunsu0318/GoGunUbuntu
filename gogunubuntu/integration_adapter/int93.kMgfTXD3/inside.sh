#!/usr/bin/env bash
set -Eeo pipefail
stage=$1
session=$2
cd -- "$stage"
mkdir out
children=()
cleanup() {
  local code=$?
  trap - EXIT
  if (( ${#children[@]} )); then
    for child in "${children[@]}"; do kill -TERM "$child" 2>/dev/null || true; done
    for child in "${children[@]}"; do wait "$child" 2>/dev/null || true; done
  fi
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
printf '%s\n' "$$" > out/supervisor.pid
source /opt/ros/humble/setup.bash
source /opt/autoware/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ENABLE_AGNOCAST=0
export ROS_LOG_DIR="$stage/out/ros" PYTHONDONTWRITEBYTECODE=1
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
export CYCLONEDDS_URI="<CycloneDDS><Domain id=\"97\"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>63</MaxAutoParticipantIndex><Tag>int93-plan-$session</Tag></Discovery></Domain></CycloneDDS>"
exec 9>>/tmp/int93-kcity-planning.lock
flock -n 9 || { printf 'INT93 planning already running\n' >&2; exit 2; }
start_node() {
  local log=$1 pkg=$2 bin=$3 prefix
  shift 3
  prefix=$(ros2 pkg prefix "$pkg")
  test -x "$prefix/lib/$pkg/$bin"
  "$prefix/lib/$pkg/$bin" --ros-args "$@" 9>&- >"out/$log" 2>&1 &
  children+=("$!")
}
start_node projector.log autoware_map_projection_loader autoware_map_projection_loader_node \
  -r __ns:=/int93 -r __node:=map_projection_loader -p "lanelet2_map_path:=$stage/lanelet2_map.osm" \
  -p "map_projector_info_path:=$stage/map_projector_info.yaml" -r '~/map_projector_info:=/map/map_projector_info'
start_node map_loader.log autoware_map_loader autoware_lanelet2_map_loader \
  -r __ns:=/int93 -r __node:=lanelet2_map_loader -p "lanelet2_map_path:=$stage/lanelet2_map.osm" \
  -p 'lanelet2_map_metadata_path:=""' -p center_line_resolution:=5.0 -p allow_unsupported_version:=true \
  -p use_waypoints:=true -p enable_selected_map_loading:=false \
  -r /map/map_projector_info:=/map/map_projector_info -r output/lanelet2_map:=/map/vector_map
start_node map_visualizer.log autoware_lanelet2_map_visualizer autoware_lanelet2_map_visualizer \
  -r __ns:=/int93 -r __node:=lanelet2_map_visualizer -r input/lanelet2_map:=/map/vector_map \
  -r output/lanelet2_map_marker:=/int93/source/map_markers
exec 8<&0
(
  cd out
  exec python3 -u "$stage/observe.py"
) <&8 8<&- 9>&- 2>out/observer.log &
children+=("$!")
for (( i=0; i<200; i++ )); do
  [[ -f out/map.ready ]] && break
  kill -0 "${children[-1]}" 2>/dev/null || exit 3
  sleep 0.15
done
[[ -f out/map.ready ]] || { printf 'K-City map marker not observed\n' >&2; exit 3; }
sed -i 's/tier4_planning_component.launch.xml/component_planning.launch.xml/g' "$stage/erp42_planning_group.launch.xml" || exit 1
ros2 launch "$stage/plan.launch.py" 9>&- >out/planning.log 2>&1 &
children+=("$!")
wait -n "${children[@]}"
