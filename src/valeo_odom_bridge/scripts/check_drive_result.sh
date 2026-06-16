#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi

PASS_COUNT=0
WARN_COUNT=0
FAIL_COUNT=0
CAN_FEEDBACK_OK=1
MODE=${1:-pre}

if [ "$MODE" != "pre" ] && [ "$MODE" != "drive" ]; then
  echo "Usage: bash check_drive_result.sh [pre|drive]"
  exit 1
fi

echo "CHECK MODE: $MODE"

pass() {
  echo "PASS: $*"
  PASS_COUNT=$((PASS_COUNT + 1))
}

warn() {
  echo "WARN: $*"
  WARN_COUNT=$((WARN_COUNT + 1))
}

fail() {
  echo "FAIL: $*"
  FAIL_COUNT=$((FAIL_COUNT + 1))
}

warn_in_pre_fail_in_drive() {
  if [ "$MODE" = "pre" ]; then
    warn "$*"
  else
    fail "$*"
  fi
}

sample_unavailable() {
  local topic=$1
  case "$topic" in
    /wheel/odom)
      warn_in_pre_fail_in_drive "$topic once unavailable"
      ;;
    /odometry/gps)
      warn "$topic once unavailable"
      ;;
    *)
      fail "$topic once unavailable"
      ;;
  esac
}

have_topic() {
  ros2 topic list 2>/dev/null | grep -qx "$1"
}

have_node() {
  ros2 node list 2>/dev/null | grep -qx "$1"
}

topic_hz_value() {
  local topic=$1
  local output
  output=$(timeout 6s ros2 topic hz "$topic" 2>/dev/null)
  printf '%s\n' "$output" | awk '/average rate:/ {rate=$3} END {print rate}'
}

check_hz() {
  local topic=$1
  local min_hz=$2
  local hz
  hz=$(topic_hz_value "$topic")
  if [ -z "$hz" ]; then
    case "$topic" in
      /wheel/odom)
        warn_in_pre_fail_in_drive "$topic hz unavailable"
        ;;
      /odometry/gps)
        warn "$topic hz unavailable"
        ;;
      *)
        fail "$topic hz unavailable"
        ;;
    esac
    return
  fi
  if awk -v hz="$hz" -v min="$min_hz" 'BEGIN {exit !(hz >= min)}'; then
    pass "$topic hz ${hz} >= ${min_hz}"
  else
    fail "$topic hz ${hz} < ${min_hz}"
  fi
}

check_covariance() {
  local topic=$1
  local label=$2
  local msg cov
  msg=$(timeout 5s ros2 topic echo --once "$topic" 2>/dev/null)
  if [ -z "$msg" ]; then
    fail "$label no message"
    return
  fi
  echo "$msg"
  cov=$(printf '%s\n' "$msg" | awk '/covariance:/ {getline; if ($1 == "-") print $2; else {gsub(/[-,]/, "", $1); print $1}; exit}')
  if [ -z "$cov" ]; then
    fail "$label covariance unavailable"
    return
  fi
  if awk -v cov="$cov" 'BEGIN {exit !(cov < 1000000)}'; then
    pass "$label covariance ok"
  else
    fail "$label covariance too large"
  fi
}

check_tf() {
  local target=$1
  local source=$2
  local outfile="/tmp/tf_${target}_${source}_$$.txt"
  timeout 5s ros2 run tf2_ros tf2_echo "$target" "$source" >"$outfile" 2>&1
  if grep -q "Translation:" "$outfile"; then
    pass "TF $target -> $source"
  else
    fail "TF $target -> $source unavailable"
  fi
  rm -f "$outfile"
}

echo "CAN CHECK"
if ! ip link show can1 >/dev/null 2>&1; then
  fail "can1 not found"
  CAN_FEEDBACK_OK=0
else
  pass "can1 found"
  CAN_DETAILS=$(ip -details link show can1)
  echo "$CAN_DETAILS"
  if echo "$CAN_DETAILS" | grep -q "state ERROR-ACTIVE"; then
    pass "can1 state ERROR-ACTIVE"
  else
    warn "can1 is not ERROR-ACTIVE"
  fi

  if timeout 3s candump can1,020:7FF 2>/dev/null | grep -q "020"; then
    pass "CAN 0x020 feedback received"
  else
    fail "CAN 0x020 feedback not received"
    CAN_FEEDBACK_OK=0
  fi

  if timeout 3s candump can1,021:7FF 2>/dev/null | grep -q "021"; then
    pass "CAN 0x021 feedback received"
  else
    fail "CAN 0x021 feedback not received"
    CAN_FEEDBACK_OK=0
  fi
fi

if [ "$CAN_FEEDBACK_OK" -ne 1 ]; then
  fail "CAN feedback not received"
  echo "CAN feedback failed; check CAN before judging EKF health."
fi

echo
echo "ROS2 NODES"
ros2 node list 2>/dev/null
for node in /can_odom_bridge /ubx_fix_bridge /gps_enu_bridge /ekf_filter_node /ekf_global_node; do
  if have_node "$node"; then
    pass "node $node exists"
  else
    fail "node $node missing"
  fi
done

echo
echo "ROS2 TOPICS"
ros2 topic list 2>/dev/null
for topic in /wheel/odom /imu/data /fix /odometry/gps /odometry/filtered /odometry/global /tf /tf_static; do
  if have_topic "$topic"; then
    pass "topic $topic exists"
  elif [ "$MODE" = "pre" ] && { [ "$topic" = "/wheel/odom" ] || [ "$topic" = "/odometry/gps" ]; }; then
    warn "topic $topic missing"
  elif [ "$topic" = "/odometry/gps" ]; then
    warn "topic $topic missing, global GPS correction unavailable"
  else
    fail "topic $topic missing"
  fi
done

echo
echo "TOPIC HZ"
check_hz /wheel/odom 40
check_hz /imu/data 40
check_hz /odometry/filtered 40
check_hz /odometry/global 20
check_hz /odometry/gps 1

echo
echo "TOPIC SAMPLES"
for topic in /wheel/odom /imu/data /fix /odometry/gps /odometry/filtered /odometry/global; do
  echo "--- $topic"
  if ! timeout 5s ros2 topic echo --once "$topic" 2>/dev/null; then
    sample_unavailable "$topic"
  fi
done

echo
echo "GPS CHECK"
FIX_MSG=$(timeout 5s ros2 topic echo --once /fix 2>/dev/null)
if [ -z "$FIX_MSG" ]; then
  fail "/fix no message"
else
  STATUS=$(printf '%s\n' "$FIX_MSG" | awk '/status:/ {getline; if ($1 == "status:") print $2; exit}')
  LAT=$(printf '%s\n' "$FIX_MSG" | awk '/latitude:/ {print $2; exit}')
  LON=$(printf '%s\n' "$FIX_MSG" | awk '/longitude:/ {print $2; exit}')
  if [ "$STATUS" = "-1" ]; then
    if [ "$MODE" = "drive" ]; then
      warn "GPS no fix, global GPS correction unavailable"
    else
      warn "GPS no fix"
    fi
  elif [ -n "$STATUS" ] && awk -v s="$STATUS" 'BEGIN {exit !(s >= 0)}'; then
    pass "GPS status.status >= 0"
  else
    fail "GPS status.status unavailable"
  fi
  if [ -n "$LAT" ] && awk -v v="$LAT" 'BEGIN {exit !(v != 0)}'; then
    pass "GPS latitude nonzero"
  else
    fail "GPS latitude is zero"
  fi
  if [ -n "$LON" ] && awk -v v="$LON" 'BEGIN {exit !(v != 0)}'; then
    pass "GPS longitude nonzero"
  else
    fail "GPS longitude is zero"
  fi
fi

echo
echo "EKF CHECK"
if [ "$CAN_FEEDBACK_OK" -eq 1 ]; then
  check_covariance /odometry/filtered "local EKF"
  check_covariance /odometry/global "global EKF"
else
  warn "EKF covariance check skipped because CAN feedback failed"
fi

echo
echo "TF CHECK"
check_tf odom base_link
check_tf map odom
check_tf map base_link

echo
echo "FINAL SUMMARY"
echo "PASS: $PASS_COUNT"
echo "WARN: $WARN_COUNT"
echo "FAIL: $FAIL_COUNT"
if [ "$FAIL_COUNT" -eq 0 ] && [ "$WARN_COUNT" -eq 0 ]; then
  echo "RESULT: PASS"
elif [ "$FAIL_COUNT" -eq 0 ] && [ "$MODE" = "pre" ]; then
  echo "RESULT: PASS_WITH_WARN"
elif [ "$FAIL_COUNT" -eq 0 ]; then
  echo "RESULT: PASS_WITH_WARN"
else
  echo "RESULT: FAIL"
fi
