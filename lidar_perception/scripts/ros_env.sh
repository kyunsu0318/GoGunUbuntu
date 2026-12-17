#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

default_workdir() {
  printf '%s\n' "${KCITY_LIDAR_WS:-${XDG_DATA_HOME:-$HOME/.local/share}/kcity_lidar_ws}"
}

source_humble() {
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ROS 2 Humble 환경을 찾을 수 없습니다. install.sh를 실행하세요." >&2
    return 1
  fi
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
  unset ROS_PACKAGE_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
  # Ubuntu system Python and colcon are paired with Humble's binary packages.
  export PATH="/usr/bin:/bin:$PATH"
  set +u
  source /opt/ros/humble/setup.bash
  set -u
}
