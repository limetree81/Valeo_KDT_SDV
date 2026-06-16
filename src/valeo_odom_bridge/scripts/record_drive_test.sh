#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

BAG_NAME="valeo_drive_test_$(date +%Y%m%d_%H%M%S)"

ros2 bag record \
  -o "$BAG_NAME" \
  /wheel/odom \
  /imu/data \
  /fix \
  /odometry/gps \
  /odometry/filtered \
  /odometry/global \
  /tf \
  /tf_static
