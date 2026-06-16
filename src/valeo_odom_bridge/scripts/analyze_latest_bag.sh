#!/usr/bin/env bash
set +uo pipefail

source /opt/ros/humble/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi

BAG_PATH=$(find "$PWD" "$HOME/ros2_ws" -maxdepth 1 -type d -name 'valeo_drive_test_*' -printf '%T@ %p\n' 2>/dev/null | sort -nr | awk 'NR==1 {print $2}')

if [ -z "$BAG_PATH" ]; then
  echo "FAIL: no valeo_drive_test_* bag found"
  exit 1
fi

INFO=$(ros2 bag info "$BAG_PATH" 2>&1)
STATUS=PASS
MISSING_TOPICS=()
ZERO_COUNT_TOPICS=()

echo "$INFO"

get_count() {
  local topic=$1
  printf '%s\n' "$INFO" | awk -v topic="$topic" '
    $0 ~ "Topic: " topic " " {
      for (i = 1; i <= NF; i++) {
        if ($i == "Count:") {
          gsub(/,/, "", $(i + 1))
          print $(i + 1)
          exit
        }
      }
    }'
}

for topic in /wheel/odom /imu/data /fix /odometry/gps /odometry/filtered /odometry/global /tf /tf_static; do
  count=$(get_count "$topic")
  if [ -z "$count" ]; then
    echo "FAIL: $topic missing"
    MISSING_TOPICS+=("$topic")
    STATUS=FAIL
  elif [ "$count" -eq 0 ]; then
    echo "FAIL: $topic count 0"
    ZERO_COUNT_TOPICS+=("$topic")
    STATUS=FAIL
  else
    echo "PASS: $topic count $count"
  fi
done

DURATION=$(printf '%s\n' "$INFO" | awk -F: '/Duration:/ {sub(/^ /, "", $2); print $2; exit}')
TOTAL_MESSAGES=$(printf '%s\n' "$INFO" | awk -F: '/Messages:/ {gsub(/^ /, "", $2); print $2; exit}')

echo
echo "BAG SUMMARY"
echo "$STATUS"
echo "bag path: $BAG_PATH"
echo "duration: ${DURATION:-unknown}"
echo "total messages: ${TOTAL_MESSAGES:-unknown}"
echo "missing topics: ${MISSING_TOPICS[*]:-none}"
echo "zero count topics: ${ZERO_COUNT_TOPICS[*]:-none}"
