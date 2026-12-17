#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/ros_env.sh"

usage() {
  echo "사용법: $0 [--workspace 경로] [--skip-apt] [--test]"
}

workspace="$(default_workdir)"
skip_apt=false
run_test=false
while (($#)); do
  case "$1" in
    --workspace) workspace="${2:?--workspace 경로 필요}"; shift ;;
    --skip-apt) skip_apt=true ;;
    --test) run_test=true ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done

source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 ]]; then
  echo "Ubuntu 22.04 Jammy가 필요합니다." >&2
  exit 1
fi

if ! $skip_apt; then
  admin=()
  if ((EUID != 0)); then admin=(sudo); fi
  "${admin[@]}" apt-get update
  if ! apt-cache show python3-colcon-common-extensions >/dev/null 2>&1; then
    "${admin[@]}" apt-get install -y --no-remove software-properties-common
    "${admin[@]}" add-apt-repository -y universe
    "${admin[@]}" apt-get update
  fi
  if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
    "${admin[@]}" apt-get install -y --no-remove ca-certificates curl
    apt_tmp="$(mktemp -d)"
    trap 'rm -rf -- "$apt_tmp"' EXIT
    release="$(curl -fsSL --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
      /usr/bin/python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')"
    [[ "$release" =~ ^[0-9]+([.][0-9]+)+$ ]]
    curl -fsSL --retry 3 -o "$apt_tmp/ros2-apt-source.deb" \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$release/ros2-apt-source_${release}.jammy_all.deb"
    chmod 755 "$apt_tmp"
    "${admin[@]}" apt-get install -y --no-remove "$apt_tmp/ros2-apt-source.deb"
    "${admin[@]}" apt-get update
  fi
  apt_packages=(
    build-essential cmake python3-colcon-common-extensions python3-yaml
    ros-humble-ros-base ros-humble-ament-cmake ros-humble-rclcpp ros-humble-rclpy
    ros-humble-rcl-interfaces
    ros-humble-geometry-msgs ros-humble-std-msgs ros-humble-sensor-msgs
    ros-humble-visualization-msgs ros-humble-rosidl-default-generators
    ros-humble-rosidl-default-runtime ros-humble-rviz2 ros-humble-ros2launch
  )
  if $run_test; then
    apt_packages+=(ros-humble-ament-cmake-gtest ros-humble-ament-cmake-pytest
      ros-humble-rmw-fastrtps-cpp python3-pytest)
  fi
  "${admin[@]}" apt-get install -y --no-remove "${apt_packages[@]}"
fi

source_humble
mkdir -p -- "$workspace"
workspace="$(cd -- "$workspace" && pwd -P)"
cd -- "$workspace"
# Only this package is discovered. Each build has its own CMake cache and install tree.
build_root="$(mktemp -d -- "$workspace/build.XXXXXXXX")"
echo "빌드 작업 공간: $build_root"
cd -- "$build_root"
test_on=OFF
if $run_test; then test_on=ON; fi
colcon build --base-paths "$here/.." --packages-select kcity_lidar_perception \
  --cmake-args "-DBUILD_TESTING=$test_on" -DCMAKE_BUILD_TYPE=Release
if $run_test; then
  (
    export ROS_LOG_DIR="$build_root/log/ros"
    set +u
    source "$build_root/install/local_setup.bash"
    set -u
    ctest --test-dir "$build_root/build/kcity_lidar_perception" --output-on-failure
  )
  colcon test-result --verbose
fi
# Publish only a completed build. Atomic on this workspace filesystem.
ln -s -- "${build_root##*/}" "$build_root/current"
mv -Tf -- "$build_root/current" "$workspace/current"
echo "설치 완료: $workspace/current"
echo "CONTROL_BLOCKED DRIVING_PERMITTED=false"
