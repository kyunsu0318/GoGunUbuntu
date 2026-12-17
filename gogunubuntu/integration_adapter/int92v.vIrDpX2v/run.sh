#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
usage() { printf '%s\n' "Usage: $0 {parked|ablc} [--replay]"; }
case ${1:-} in
  parked) scenario=parked; replay=1 ;;
  ablc) scenario=ablc; replay=0 ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac
if (( $# == 2 )) && [[ $2 == --replay ]]; then
  replay=1
elif (( $# != 1 )); then
  usage >&2; exit 2
fi

run=$(mktemp -d "$here/run.XXXXXXXX")
printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$run"
container=${INT92V_CONTAINER:-autoware-morai}
stage=
viewer_pid=
rviz_pid=
live_pid=
trace=$run/frames.jsonl

cleanup() {
  local code=$?
  trap - EXIT
  set +e
  if [[ -n $live_pid ]] && kill -0 "$live_pid" 2>/dev/null; then
    docker exec "$container" bash -c       'if read -r pid < "$1/supervisor.pid"; then kill -TERM "$pid"; fi' _ "$stage" >/dev/null 2>&1
    wait "$live_pid"
  fi
  if [[ -n $rviz_pid ]]; then kill "$rviz_pid" 2>/dev/null; wait "$rviz_pid" 2>/dev/null; fi
  if [[ -n $viewer_pid ]]; then kill "$viewer_pid" 2>/dev/null; wait "$viewer_pid" 2>/dev/null; fi
  return "$code"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if (( replay == 0 )); then
  if ! docker inspect -f '{{.State.Running}}' "$container" 2>"$run/docker.log" | grep -qx true; then
    printf 'Docker 접근 권한과 실행 중인 컨테이너를 확인할 수 없습니다. 일반 터미널에서 실행하세요.\n' >&2
    exit 2
  fi
fi
set +u
source /opt/ros/humble/setup.bash
set -u
command -v rviz2 >"$run/rviz2.path" || { printf '설치된 RViz2를 찾을 수 없습니다.\n' >&2; exit 2; }
if [[ -z ${DISPLAY:-} ]]; then
  printf 'DISPLAY를 찾을 수 없습니다. 데스크톱 세션의 일반 터미널에서 실행하세요.\n' >&2
  exit 2
fi
if command -v xdpyinfo >/dev/null && ! timeout 5 xdpyinfo -display "$DISPLAY" > /dev/null 2>"$run/display.log"; then
  printf 'DISPLAY %s에 접근할 수 없습니다. 데스크톱 세션의 일반 터미널에서 실행하세요.\n' "$DISPLAY" >&2
  exit 2
fi

# RViz and its relay share a private DDS discovery tag. Autoware stays in
# the original, untagged localhost-only domain. The JSON stream is read-only.
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=$run/ros PYTHONDONTWRITEBYTECODE=1 QT_QPA_PLATFORM=xcb
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
export CYCLONEDDS_URI="<CycloneDDS><Domain id=\"97\"><Discovery><Tag>int92v-${run##*.}</Tag></Discovery></Domain></CycloneDDS>"
reference=$base/int92r.woIi7bNw
(cd -- "$reference" && sha256sum -c synthetic.sha256) >"$run/map_hash.log"
viewer_args=("$scenario")
if (( replay == 0 )); then
  route=$reference/run.TYerv1bU/route_report.json
  printf '%s  %s\n' d73ebbddf6edc50f729d2f81216e28cc70f383266cde03c5641477d0624d445d "$route" |
    sha256sum -c - >>"$run/map_hash.log"
  stage=$(docker exec "$container" mktemp -d /tmp/int92v.XXXXXXXX)
  python3 "$here/stage_live.py" "$run/staged"
  for file in "$run/staged/behavior.py" "$run/staged/in_container.sh" "$route" \
    "$reference/movement.py" "$reference/synthetic.osm" "$reference/map_projector_info.yaml" \
    "$base/int92n.u4DG1kK5/geometry.py" "$base/int92p.VNiLwyw7/placement.py" "$base/int92q.Q6wO8Li6/scenarios.py" \
    "$base/int92b.fEtaX3gF/behavior_fixture.py" "$base/int92b.fEtaX3gF/test_behavior.py" \
    "$here/capture.py" "$here/session_data.py"; do
    docker cp "$file" "$container:$stage/"
  done
  touch "$trace"
  viewer_args+=(--trace "$trace")
fi
python3 -u "$here/viewer.py" "${viewer_args[@]}" --ready "$run/viewer.ready" >"$run/viewer.log" 2>&1 &
viewer_pid=$!
rviz2 -d "$here/int92v.rviz" --ros-args -r __ns:=/int92v >"$run/rviz2.log" 2>&1 &
rviz_pid=$!
for (( attempt=0; attempt<70; attempt++ )); do
  [[ -f "$run/viewer.ready" ]] && break
  if ! kill -0 "$viewer_pid" 2>/dev/null || ! kill -0 "$rviz_pid" 2>/dev/null; then
    printf 'RViz2 또는 ROS2 표시 노드 시작에 실패했습니다. %s 로그를 확인하세요.\n' "$run" >&2
    exit 3
  fi
  sleep 0.10
done
[[ -f "$run/viewer.ready" ]] || { printf 'ROS2 표시 노드 준비 시간이 초과되었습니다.\n' >&2; exit 3; }
if (( replay == 0 )); then
  (
    set +e
    docker exec "$container" bash --noprofile --norc "$stage/in_container.sh" "$stage" 2>&1 |
      awk -v trace="$trace" '
        /^INT92V_FRAME / {print substr($0,14) >> trace; fflush(trace); next}
        /^INT92V_RESULT / {result=substr($0,15); next}
        {print; fflush()}
        END {if (result != "") {print result >> trace; fflush(trace)}}
      ' >"$run/console.log"
    code=$?
    if (( code != 0 )); then
      printf '{"status":"INT92S live / runner or capture error (%d)"}\n' "$code" >>"$trace"
    fi
    mkdir -p "$run/autoware"
    docker cp "$container:$stage/out/." "$run/autoware/" 2>>"$run/console.log"
    exit "$code"
  ) &
  live_pid=$!
fi
set +e
wait -n "$viewer_pid" "$rviz_pid"
viewer_code=$?
set -e
exit "$viewer_code"
