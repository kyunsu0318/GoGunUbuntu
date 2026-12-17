#!/usr/bin/env bash
# Executed by run.sh inside the existing Autoware container.
set -eo pipefail

map_dir=$1
lanelet_params=$2
osm=$map_dir/lanelet2_map.osm
projector_yaml=$map_dir/map_projector_info.yaml
projection=/int25/map/map_projector_info
vector=/int25/map/vector_map
markers=/int30/map/markers

source /opt/ros/humble/setup.bash
source /opt/autoware/setup.bash
int30_apply_dds

fail() {
  printf '%s\n' "$*" >&2
  exit 1
}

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

# Lock the shared /tmp directory via a separate lock file for this ROS domain.
# The file is kept so a later session always locks the same inode.
exec 9>>"/tmp/erp42-int30-map.domain-${ROS_DOMAIN_ID:-0}.lock"
flock -n 9 || fail '이 ROS 도메인에서 INT-30 지도 세션이 이미 실행 중입니다.'
printf 'INT30 지도 감독 PID %s (Docker 내부)\n' "$$"

start_node() {
  local package=$1 executable=$2 prefix bin
  shift 2
  prefix=$(ros2 pkg prefix "$package")
  bin=$prefix/lib/$package/$executable
  [[ -x "$bin" ]] || fail "Autoware 실행 파일을 찾을 수 없습니다: $bin"
  # Close the supervisor's lock descriptor in the child.
  "$bin" --ros-args "$@" 9>&- &
  pids+=("$!")
}

dds_init_failed() {
  grep -Eiq \
    -e 'rmw_(create_node|init)|RCL_RET_RMW_FAILED_TO_INIT' \
    -e '(failed|unable) to (create|initialize).*(domain|participant|middleware|RMW)' \
    -e 'could not create.*(domain|participant)' \
    -e 'failed to (increase|set).*socket receive buffer' <<<"$1"
}

report_dds_init_failure() {
  printf 'DDS 초기화 실패 (%s, domain=%s, RMW=%s)\n%s\n' \
    "$1" "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$2" >&2
}

publisher_count() {
  local topic=$1 info status=0 count
  info=$(LC_ALL=C ros2 topic info "$topic" --no-daemon --spin-time 1.0 2>&1) || status=$?
  if dds_init_failed "$info"; then
    report_dds_init_failure "$topic 발행자 조회" "$info"
    return 1
  fi
  if (( status != 0 )) && grep -Fxq "Unknown topic '$topic'" <<<"$info"; then
    printf '0\n'
    return
  fi
  count=$(awk '/^Publisher count: / {print $3}' <<<"$info")
  if (( status != 0 )) || [[ ! "$count" =~ ^[0-9]+$ ]]; then
    printf '기존 지도 발행자 확인 실패 (%s, exit=%s)\n%s\n' "$topic" "$status" "$info" >&2
    return 1
  fi
  printf '%s\n' "$count"
}

read_field() {
  local topic=$1 output status=0
  output=$(LC_ALL=C timeout 30s ros2 topic echo "$topic" "$2" --once --no-daemon \
    --qos-reliability reliable --qos-durability transient_local --field "$3" 2>&1) || status=$?
  if dds_init_failed "$output"; then
    report_dds_init_failure "$topic 메시지 수신" "$output"
    return 1
  fi
  if (( status == 124 )); then
    printf '지도 메시지 수신 시간 초과 (%s, 30초)\n%s\n' "$topic" "$output" >&2
    return 1
  fi
  if (( status != 0 )); then
    printf '지도 메시지 수신 실패 (%s, exit=%s)\n%s\n' "$topic" "$status" "$output" >&2
    return 1
  fi
  printf '%s\n' "$output"
}

count=$(publisher_count "$projection") || exit 1
case "$count" in
  0)
    [[ -r "$osm" && -r "$projector_yaml" ]] || fail "지도 또는 프로젝터 파일을 읽을 수 없습니다: $map_dir"
    start_node autoware_map_projection_loader autoware_map_projection_loader_node \
      -r __ns:=/int30 -r __node:=map_projection_loader \
      -p "map_projector_info_path:=$projector_yaml" -p "lanelet2_map_path:=$osm" \
      -r "/map/map_projector_info:=$projection" -r "~/map_projector_info:=$projection"
    ;;
  1) printf '기존 프로젝터 발행자 재사용 %s\n' "$projection" ;;
  *) fail "프로젝터 발행자를 단일 출처로 확인할 수 없습니다: $projection" ;;
esac
projector_type=$(read_field "$projection" autoware_map_msgs/msg/MapProjectorInfo projector_type) || exit 1
grep -Fxq Local <<<"$projector_type" || fail "프로젝터 유형이 Local이 아닙니다: $projector_type"

count=$(publisher_count "$vector") || exit 1
case "$count" in
  0)
    [[ -r "$osm" && -r "$lanelet_params" ]] || fail "지도 또는 INT-29A 파라미터를 읽을 수 없습니다: $osm / $lanelet_params"
    # Preserve the INT-25 node name so a scoped INT-29A YAML can apply.
    start_node autoware_map_loader autoware_lanelet2_map_loader \
      -r __ns:=/int25 -r __node:=lanelet2_map_loader \
      --params-file "$lanelet_params" -p "lanelet2_map_path:=$osm" \
      -r "/map/map_projector_info:=$projection" \
      -r /map/vector_map:=/int25/map/vector_map \
      -r "output/lanelet2_map:=$vector"
    ;;
  1) printf '기존 벡터 지도 발행자 재사용 %s\n' "$vector" ;;
  *) fail "벡터 지도 발행자를 단일 출처로 확인할 수 없습니다: $vector" ;;
esac
header=$(read_field "$vector" autoware_map_msgs/msg/LaneletMapBin header) || exit 1
grep -Fxq 'frame_id: map' <<<"$header" || fail "벡터 지도 프레임이 map이 아닙니다: $header"

count=$(publisher_count "$markers") || exit 1
[[ "$count" == 0 ]] || fail "INT-30 마커 토픽에 이미 발행자가 있습니다: $markers"
start_node autoware_lanelet2_map_visualizer autoware_lanelet2_map_visualizer \
  -r __ns:=/int30 -r __node:=lanelet2_map_visualizer \
  -r "input/lanelet2_map:=$vector" \
  -r "output/lanelet2_map_marker:=$markers"
printf 'Lanelet2 시각화 노드 시작 %s. 종료 Ctrl+C.\n' "$markers"
wait -n "${pids[@]}"
