#!/usr/bin/env bash

# Apply after the final ROS/Autoware/MORAI setup in the process that launches ROS.
int30_apply_dds() {
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_DOMAIN_ID=0
  export ROS_LOCALHOST_ONLY=0
  export ENABLE_AGNOCAST=0
  unset CYCLONEDDS_URI
}
