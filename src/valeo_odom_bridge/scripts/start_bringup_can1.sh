#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

"$SCRIPT_DIR/setup_can1.sh"
"$SCRIPT_DIR/reset_encoder_can1.sh"

ros2 launch valeo_odom_bridge full_bringup.launch.py \
  can_channel:=can1 \
  gps_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 \
  gps_baud:=115200
