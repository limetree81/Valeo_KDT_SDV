#!/usr/bin/env bash
# [0-1] 소프트웨어 단위테스트 — 하드웨어 불요. 지금 실행 가능.
#   valeo_system 설정 가드 + lidar_perception 코어 단위테스트를 돌린다.
set -o pipefail
ID="0-1"; TITLE="소프트웨어 단위테스트 (config 가드 + lidar_perception)"
echo "============================================================"
echo "[$ID] $TITLE"
echo "------------------------------------------------------------"

source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null

fail() { echo "------------------------------------------------------------";
         echo "RESULT: FAIL"; echo "CODE  : $1"; echo "REASON: $2";
         [ -n "${3:-}" ] && echo "HINT  : $3"; echo "============================================================"; exit 1; }

command -v pytest >/dev/null 2>&1 || python3 -c "import pytest" 2>/dev/null \
  || fail "ENV_DEPS" "pytest 없음" "pip install pytest"

rc=0
echo ">> valeo_system 설정 가드"
( cd "$HOME/ros2_ws/src/valeo_system" && \
  PYTHONPATH="$PWD:$PYTHONPATH" python3 -m pytest test/ -q ) || rc=1

echo ">> lidar_perception 코어 단위테스트"
( cd "$HOME/ros2_ws/src/lidar_perception" && \
  PYTHONPATH="$PWD:$PYTHONPATH" python3 -m pytest test/ -q ) || rc=1

echo "------------------------------------------------------------"
if [ "$rc" -eq 0 ]; then
  echo "RESULT: PASS"; echo "REASON: 모든 단위테스트 통과"
  echo "============================================================"; exit 0
else
  fail "VAL_RANGE" "단위테스트 중 실패 항목 있음 (위 pytest 출력 확인)"
fi
