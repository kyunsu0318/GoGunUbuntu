#!/usr/bin/env bash
set -Eeuo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
base=$(dirname -- "$here")
container=${INT94_CONTAINER:-autoware-morai}
stage=${INT94_INT93_STAGE:-/tmp/int93.MzMT8PHI}
old_run=${INT94_INT93_RUN:-$base/int93.kMgfTXD3/run.UP0YSK56}
run=$(mktemp -d "$here/run.XXXXXXXX")
printf 'WORKSPACE=%s\nCONTROL_BLOCKED\nDRIVING_PERMITTED=false\n' "$run"
if ! docker inspect -f '{{.State.Running}}' "$container" 2>"$run/docker.log" | grep -qx true; then
  printf '이 셸의 Docker 접근이 차단됐습니다. 현재 세션을 유지한 채 일반 Ubuntu 터미널에서 같은 명령을 실행하세요.\n' >&2
  exit 2
fi
if [[ -f "$old_run/frames.jsonl" ]]; then
  stat -c '%n | %s bytes | mtime epoch %Y' -- "$old_run/frames.jsonl" >"$run/int93_trace_before.txt"
fi
args=()
rviz=0
for arg in "$@"; do
  if [[ $arg == --rviz ]]; then
    rviz=1
  else
    args+=("$arg")
  fi
done
overlay_pid=
cleanup() {
  if [[ -n $overlay_pid ]]; then
    kill "$overlay_pid" 2>/dev/null || true
    wait "$overlay_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
if (( rviz )); then
  if [[ ! -f "$old_run/viewer.ready" || ! -f "$old_run/rviz2.path" ]]; then
    printf '기존 INT93 RViz 세션 흔적이 없습니다. INT94_INT93_RUN 경로를 확인하세요.\n' >&2
    exit 2
  fi
  (
    set +u
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$run/rviz_logs"
    unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
    export CYCLONEDDS_URI="<CycloneDDS><Domain id=\"97\"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>63</MaxAutoParticipantIndex><Tag>int93-rviz-${old_run##*.}</Tag></Discovery></Domain></CycloneDDS>"
    exec python3 -u "$here/rviz_overlay.py" "$run/latest_frame.json"
  ) >"$run/rviz_overlay.log" 2>&1 &
  overlay_pid=$!
  args+=(--follow)
  printf '기존 RViz2의 MarkerArray 표시에서 /int94/live_markers를 선택하세요.\n'
fi
docker exec -i "$container" python3 -u -c "$(cat "$here/attach.py")" "$stage" "${args[@]}" \
  <"$here/probe.py" 2>"$run/probe.log" |
  python3 -u "$here/record.py" "$run"
if [[ -f "$old_run/frames.jsonl" ]]; then
  stat -c '%n | %s bytes | mtime epoch %Y' -- "$old_run/frames.jsonl" >"$run/int93_trace_after.txt"
fi
if [[ -f "$run/summary.json" ]]; then
  printf 'SUMMARY=%s\n' "$run/summary.json"
fi
