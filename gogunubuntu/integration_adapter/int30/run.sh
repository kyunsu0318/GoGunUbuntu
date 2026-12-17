#!/usr/bin/env bash
set -eo pipefail

base_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
container=${INT30_CONTAINER:-autoware-morai}
ego_overlay=${INT30_EGO_SETUP:-/tmp/erp42-msgs-int23.RCbq1IPY/install/setup.bash}
gui_tf=/int30/rviz/tf
source "$base_dir/dds_env.sh"

fail() {
  printf '%s\n' "$*" >&2
  exit 1
}

in_container() {
  local command=$1
  shift
  [[ -t 0 && -t 1 ]] || fail '일반 대화형 터미널에서 실행하세요. Ctrl+C로 현재 프로세스를 종료할 수 있습니다.'
  exec docker exec -it "$container" bash --noprofile --norc -c \
    "$(declare -f int30_apply_dds)"$'\n'"$command" "$@"
}

case "${1:-}" in
  map)
    map_dir=${INT30_MAP_DIR:-/tmp/erp42-map-int26.lbedcKfO}
    lanelet_params=${INT30_LANELET_PARAMS:-/tmp/erp42-int29a.P9TSxw3h/lanelet.param.yaml}
    in_container "$(cat "$base_dir/map.sh")" int30-map "$map_dir" "$lanelet_params"
    ;;
  ego)
    # Prefer the exact INT-23 overlay in the environment where it is readable.
    if [[ -r "$ego_overlay" && ${INT30_EGO_LOCATION:-auto} != docker ]]; then
      source /opt/ros/humble/setup.bash
      source "$ego_overlay"
      int30_apply_dds
      printf 'INT30 ERP42 마커 PID %s (호스트)\n' "$$"
      exec /usr/bin/python3 -u "$base_dir/ego_marker.py" --ros-args -r "/tf:=$gui_tf"
    fi
    [[ ${INT30_EGO_LOCATION:-auto} != host ]] || fail "호스트 overlay를 읽을 수 없습니다: $ego_overlay"
    in_container '
      set -e
      source /opt/ros/humble/setup.bash
      test -r "$1" || { printf "컨테이너 overlay를 읽을 수 없습니다: %s\n" "$1" >&2; exit 1; }
      source "$1"
      int30_apply_dds
      printf "INT30 ERP42 마커 PID %s (Docker 내부)\n" "$$"
      exec /usr/bin/python3 -u -c "$2" --ros-args -r "/tf:=$3"
    ' int30-ego "$ego_overlay" "$(cat "$base_dir/ego_marker.py")" "$gui_tf"
    ;;
  rviz)
    [[ -n ${DISPLAY:-} || -n ${WAYLAND_DISPLAY:-} ]] || fail 'GUI 로그인 세션의 터미널에서 실행하세요.'
    source /opt/ros/humble/setup.bash
    int30_apply_dds
    printf 'INT30 RViz 실행 PID %s (호스트)\n' "$$"
    exec rviz2 -d "$base_dir/erp42_light.rviz" --ros-args \
      -r __node:=int30_rviz -r "/tf:=$gui_tf" -r /tf_static:=/int30/rviz/tf_static
    ;;
  *)
    printf 'Usage: bash %s {map|ego|rviz}\n' "$0" >&2
    exit 2
    ;;
esac
