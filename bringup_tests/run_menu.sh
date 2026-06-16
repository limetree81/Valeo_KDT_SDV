#!/usr/bin/env bash
# Interactive wrapper for the numbered bringup tests.
set -eo pipefail
cd "$(dirname "$0")"

source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null || true

exec python3 test_menu.py "$@"
