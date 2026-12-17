#!/usr/bin/env bash
# Invoked by run.sh inside the existing container.
set -eo pipefail

mode=$1
vehicle_yaml=$2
verifier=$3
source /opt/ros/humble/setup.bash
source /opt/autoware/setup.bash
int30_apply_dds

package=autoware_mission_planner_universe
map_topic=/int25/map/vector_map
projector_topic=/int25/map/map_projector_info
odom_topic=/localization/kinematic_state

fail() {
  printf '%s\n' "$*" >&2
  exit 1
}

inspect() {
  /usr/bin/python3 -B -c "$verifier" "$@"
}

read_inputs() {
  local projector header odometry
  projector=$(timeout 10s ros2 topic echo "$projector_topic" autoware_map_msgs/msg/MapProjectorInfo \
    --no-daemon --once --qos-reliability reliable --qos-durability transient_local --field projector_type) ||
    fail "지도 프로젝터 수신 실패: $projector_topic"
  grep -Fxq Local <<<"$projector" || fail "지도 프로젝터가 Local이 아닙니다: $projector"
  printf '프로젝터 %s: Local\n' "$projector_topic"

  header=$(timeout 15s ros2 topic echo "$map_topic" autoware_map_msgs/msg/LaneletMapBin \
    --no-daemon --once --qos-reliability reliable --qos-durability transient_local --field header) ||
    fail "벡터 지도 수신 실패: $map_topic"
  grep -Fxq 'frame_id: map' <<<"$header" || fail "벡터 지도 프레임 확인 실패: $header"
  printf '%s\n' "$header"

  odometry=$(timeout 10s ros2 topic echo "$odom_topic" nav_msgs/msg/Odometry \
    --no-daemon --once --qos-reliability reliable) ||
    fail "Odometry 수신 실패: $odom_topic"
  inspect odometry <<<"$odometry"
}

if [[ "$mode" == status ]]; then
  read_inputs
  inspect graph "$map_topic" "$odom_topic"
  exit
fi

if [[ "$mode" == start ]]; then
  vehicle_parameters=$(inspect vehicle "$vehicle_yaml")
  mapfile -t vehicle_parameters <<<"$vehicle_parameters"
fi
share=$(ros2 pkg prefix --share "$package")
bin=$(ros2 pkg prefix "$package")/lib/$package
config=$share/config/mission_planner.param.yaml
[[ -x "$bin/mission_planner" && -x "$bin/route_selector" && -r "$config" ]] ||
  fail "Universe 두 실행 파일 또는 planner YAML 미확인: $share"
inspect layout "$share"
if [[ "$mode" == check ]]; then
  if [[ -n "$vehicle_yaml" ]]; then
    inspect vehicle "$vehicle_yaml" >/dev/null
  fi
  read_inputs
  printf '%s\n' '입력 수신 확인. Mission Planner와 Route Selector 시작은 start로 수행합니다.'
  exit
fi

pids=()
cleanup() {
  trap '' INT TERM HUP
  if (( ${#pids[@]} )); then
    kill -TERM "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
exec 9>>/tmp/erp42-int39-domain-0.lock
flock -n 9 || fail 'INT-39 세션이 이미 실행 중입니다.'
nodes=$(ros2 node list --no-daemon --spin-time 1.0)
if grep -Eq '^/int39(/|$)' <<<"$nodes"; then
  fail '기존 /int39 노드를 발견했습니다.'
fi
read_inputs

# Known Universe interfaces are private. Contain common absolute route names as well.
isolation=(-r __ns:=/int39
  -r /tf:=/int39/tf -r /tf_static:=/int39/tf_static)
for old_namespace in /planning /planning/mission_planning /planning/mission_planning/mission_planner; do
  for endpoint in route state route_state clear_route set_lanelet_route set_waypoint_route set_preferred_primitive; do
    isolation+=(-r "$old_namespace/$endpoint:=/int39/isolated$old_namespace/$endpoint")
  done
done
vehicle_args=()
for parameter in "${vehicle_parameters[@]}"; do
  vehicle_args+=(-p "$parameter")
done

"$bin/mission_planner" --ros-args "${isolation[@]}" -r __node:=mission_planner \
  --params-file "$config" "${vehicle_args[@]}" -p use_sim_time:=false \
  -r "~/input/vector_map:=$map_topic" -r "~/input/odometry:=$odom_topic" \
  9>&- &
pids+=("$!")

"$bin/route_selector" --ros-args "${isolation[@]}" -r __node:=route_selector \
  -p use_sim_time:=false \
  -r '~/planner/clear_route:=/int39/mission_planner/clear_route' \
  -r '~/planner/set_lanelet_route:=/int39/mission_planner/set_lanelet_route' \
  -r '~/planner/set_waypoint_route:=/int39/mission_planner/set_waypoint_route' \
  -r '~/planner/route:=/int39/mission_planner/route' \
  -r '~/planner/state:=/int39/mission_planner/state' \
  9>&- &
pids+=("$!")

inspect graph "$map_topic" "$odom_topic"
printf '%s\n' 'INT-39 입력 및 UNSET 상태 확인. 종료는 이 터미널에서 Ctrl+C.'
wait -n "${pids[@]}"
