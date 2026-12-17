#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/ros_env.sh"

usage() {
  echo "사용법: $0 [--workspace 경로] [--sensor-file 경로] [--input-topic 이름] [--timeout 초] [--rviz] [--preflight-only]"
}

workspace="$(default_workdir)"
topic=/lidar/points
timeout=12
rviz=false
preflight_only=false
sensor=()
while (($#)); do
  case "$1" in
    --workspace) workspace="${2:?--workspace 경로 필요}"; shift ;;
    --sensor-file) sensor=(--sensor-file "${2:?--sensor-file 경로 필요}"); shift ;;
    --input-topic) topic="${2:?--input-topic 이름 필요}"; shift ;;
    --timeout) timeout="${2:?--timeout 초 필요}"; shift ;;
    --rviz) rviz=true ;;
    --preflight-only) preflight_only=true ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done

source_humble
if [[ ! -f "$workspace/current/install/local_setup.bash" ]]; then
  echo "설치 결과를 찾을 수 없습니다. 먼저 install.sh를 실행하세요." >&2
  exit 1
fi
installed="$(cd -- "$workspace/current/install" && pwd -P)"
workspace="$(cd -- "$workspace" && pwd -P)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$workspace/log/ros}"
mkdir -p -- "$ROS_LOG_DIR"
set +u
source "$installed/local_setup.bash"
set -u
prefix="$(ros2 pkg prefix kcity_lidar_perception)"
share="$prefix/share/kcity_lidar_perception"
params="$share/config/porter2.param.yaml"
"$prefix/lib/kcity_lidar_perception/preflight.py" "${sensor[@]}" \
  --profile "$share/config/porter2.sensor.yaml" --params-file "$params" \
  --input-topic "$topic" --timeout "$timeout"
if $preflight_only; then exit 0; fi
exec ros2 launch kcity_lidar_perception perception.launch.py \
  "input_topic:=$topic" "params_file:=$params" "rviz:=$rviz"
