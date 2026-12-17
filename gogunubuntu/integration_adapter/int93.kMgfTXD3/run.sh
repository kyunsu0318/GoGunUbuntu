#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
team=$base/../latest/hyojun-int7/ERP42_WEBAPP_INTEGRATION
osm=$base/int76.BZoH9DzD/lanelet2_map.osm
container=${INT93_CONTAINER:-autoware-morai}
mode=${1:-}
case "$mode" in
  map|connect) ;;
  *) printf 'Usage: %s {map|connect}\n' "$0" >&2; exit 2 ;;
esac
run=$(mktemp -d "$here/run.XXXXXXXX")
export INT93_SESSION=${run##*.}
printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$run"
if ! docker inspect -f '{{.State.Running}}' "$container" 2>"$run/docker.log" | grep -qx true; then
  printf '실행 중인 Autoware 컨테이너에 접근 가능한 일반 터미널에서 실행하세요.\n' >&2
  exit 2
fi
[[ -n ${DISPLAY:-} ]] || { printf 'DISPLAY가 설정된 데스크톱 터미널이 필요합니다.\n' >&2; exit 2; }
if command -v xdpyinfo >/dev/null; then
  timeout 5 xdpyinfo -display "$DISPLAY" >/dev/null 2>"$run/display.log" ||
    { printf 'DISPLAY 접근 실패, %s/display.log 참고\n' "$run" >&2; exit 2; }
fi
set +u
source /opt/ros/humble/setup.bash
set -u
command -v rviz2 >"$run/rviz2.path"
printf '%s  %s\n' 1f5a782f54297aafae5c06b6a6e3efde894bfba8eca85af89df91e64cb40a3ba "$osm" |
  sha256sum -c - >"$run/map_hash.log"
cmp -- "$osm" "$team/01_map/lanelet2_map.osm"
printf '%s  %s\n' dea306130b53aed513dc71b60d8bb091bbc7d25b6bed2e95603c95cc3452d2cc \
    "$team/05_launch/erp42_planning_group.launch.xml" | sha256sum -c - >"$run/launch_hash.log"
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$run/ros"
trace=$run/frames.jsonl
fifo=$run/native.pipe
: >"$trace"
mkfifo "$fifo"
exec 4<>"$fifo"
stage=
native_pid=
pipeline=
rviz_pid=
relay_pid=
cleanup() {
  local code=$?
  set +e
  trap - EXIT
  if [[ -n $stage ]] && [[ -n $pipeline ]]; then
    docker exec "$container" bash -c '
      for (( i=0; i<30; i++ )); do
        if [[ -s $1/out/supervisor.pid ]]; then
          read -r pid < "$1/out/supervisor.pid"
          kill -TERM "$pid" 2>/dev/null || true
          break
        fi
        sleep 0.1
      done
    ' _ "$stage" >"$run/container_stop.log" 2>&1
  fi
  for pid in "$native_pid" "$rviz_pid" "$relay_pid"; do
    if [[ -n $pid ]]; then kill "$pid" 2>/dev/null; wait "$pid" 2>/dev/null; fi
  done
  if [[ -n $pipeline ]]; then wait "$pipeline"; fi
  return "$code"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

gui_env() {
  export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp QT_QPA_PLATFORM=xcb
  unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
  export CYCLONEDDS_URI="<CycloneDDS><Domain id=\"97\"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>63</MaxAutoParticipantIndex><Tag>int93-rviz-$INT93_SESSION</Tag></Discovery></Domain></CycloneDDS>"
}
(
  gui_env
  exec python3 -u "$here/render.py" "$trace" "$osm" "$run/viewer.ready"
) 4>&- >"$run/viewer.log" 2>&1 &
relay_pid=$!
(
  gui_env
  exec rviz2 -d "$here/int93.rviz" --ros-args -r __ns:=/int93
) 4>&- >"$run/rviz.log" 2>&1 &
rviz_pid=$!
for (( i=0; i<150; i++ )); do
  [[ -f $run/viewer.ready ]] && break
  kill -0 "$relay_pid" "$rviz_pid" 2>/dev/null ||
    { printf 'RViz2/relay 시작 실패, 로그를 확인하세요.\n' >&2; exit 3; }
  sleep 0.1
done
[[ -f $run/viewer.ready ]] || exit 3

if [[ $mode == connect ]]; then
  morai_setup=${INT93_MORAI_SETUP:-$HOME/morai_ws/install/setup.bash}
  [[ -r $morai_setup ]] || { printf 'MORAI 메시지 ROS overlay를 찾을 수 없습니다.\n' >&2; exit 2; }
  (
    set +u
    source "$morai_setup"
    export ROS_DOMAIN_ID="${INT93_MORAI_DOMAIN:-0}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
    unset CYCLONEDDS_URI
    if [[ -n ${INT93_MORAI_DDS_URI:-} ]]; then export CYCLONEDDS_URI=$INT93_MORAI_DDS_URI; fi
    export PYTHONPATH="$team/03_ros2_bridge:${PYTHONPATH:-}"
    exec python3 -u "$here/native.py"
  ) >"$fifo" 4>&- 2>"$run/native.log" &
  native_pid=$!
fi
stage=$(docker exec "$container" mktemp -d /tmp/int93.XXXXXXXX)
for file in "$here/inside.sh" "$here/observe.py" "$here/plan.launch.py" "$osm" \
  "$team/01_map/map_projector_info.yaml" "$team/05_launch/erp42_planning_group.launch.xml"; do
  docker cp "$file" "$container:$stage/"
done
(
  set +e
  docker exec -i "$container" bash --noprofile --norc "$stage/inside.sh" "$stage" "$INT93_SESSION" <&4 |
    awk -v trace="$trace" '/^INT93 / {print substr($0,7) >> trace; fflush(trace); next} {print; fflush()}'
  rc=$?
  mkdir -p "$run/autoware"
  docker cp "$container:$stage/out/." "$run/autoware/" >&2
  exit "$rc"
) >"$run/console.log" 2>&1 &
pipeline=$!
for (( i=0; i<450; i++ )); do
  if (( i % 10 == 0 )) && [[ -f $run/map.ready && ! -f $run/planner.ready ]]; then
    if docker exec "$container" python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
assert d["map_received"] is True
assert len(d["planner"]) == 1
assert d["planner"][0][0] == "behavior_path_planner"
assert d["control"] == "CONTROL_BLOCKED"
assert d["driving_permitted"] is False
print(json.dumps(d, indent=2))
' "$stage/out/diagnostics.json" >"$run/planner_probe.tmp" 2>/dev/null; then
      mv "$run/planner_probe.tmp" "$run/planner_probe.json"
      touch "$run/planner.ready"
    fi
  fi
  [[ -f $run/map.ready && -f $run/planner.ready ]] && break
  kill -0 "$pipeline" "$rviz_pid" "$relay_pid" 2>/dev/null ||
    { printf '지도 또는 플래닝 시작 실패. %s 로그를 확인하세요.\n' "$run" >&2; exit 3; }
  if [[ -n $native_pid ]]; then kill -0 "$native_pid" 2>/dev/null || exit 3; fi
  sleep 0.1
done
[[ -f $run/map.ready && -f $run/planner.ready ]] ||
  { printf '지도 또는 플래닝 준비 시간 초과. %s 로그를 확인하세요.\n' "$run" >&2; exit 3; }
if [[ $mode == connect ]]; then
  printf 'Native 수신 대기 중입니다. MORAI에서 기존 K-City 2025/ERP42 장면을 정지 상태로 열고 기존 Native ROS2 프로필을 연결하세요.\n'
fi
printf 'DISPLAY/RViz 로그와 진단 위치: %s\n' "$run"
waiters=("$rviz_pid" "$relay_pid" "$pipeline")
if [[ -n $native_pid ]]; then waiters+=("$native_pid"); fi
wait -n "${waiters[@]}"
