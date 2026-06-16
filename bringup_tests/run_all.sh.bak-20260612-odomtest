#!/usr/bin/env bash
# 번호 순서대로 테스트를 실행하고 PASS/FAIL/INCONCLUSIVE를 집계한다.
#
# 사용법:
#   ./run_all.sh           # 전체(블로킹/위험 테스트 제외) 순서대로
#   ./run_all.sh 0         # 0단계만 (0-*)
#   ./run_all.sh 0 1 3     # 지정 단계만
#   RUN_INTERACTIVE=1 ./run_all.sh   # 1-6(액추에이션) 같은 수동 테스트도 포함
#
# 종료코드 규약: 0=PASS 1=FAIL 2=INCONCLUSIVE
# 항상 제외: 6-1(라이브 모니터 — 블로킹). 기본 제외: 1-6(액추에이션 — 위험/수동).
set -o pipefail
cd "$(dirname "$0")"

source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null

STAGES=("$@")
want() {  # 인자 없으면 전부, 있으면 첫 글자(단계)가 일치할 때만
  [ "${#STAGES[@]}" -eq 0 ] && return 0
  local s="${1:0:1}"
  for w in "${STAGES[@]}"; do [ "$w" = "$s" ] && return 0; done
  return 1
}

pass=0; fail=0; inc=0; skip=0
declare -a SUMMARY

for f in $(ls [0-9]-[0-9]_*.sh [0-9]-[0-9]_*.py 2>/dev/null | sort -t- -k1,1n -k2,2n); do
  base="${f%.*}"
  want "$base" || continue
  if [ "$base" = "6-1_drive_monitor" ]; then SUMMARY+=("SKIP  $base (라이브 모니터)"); skip=$((skip+1)); continue; fi
  if [ "$base" = "1-6_stm32_safety_test" ] && [ "${RUN_INTERACTIVE:-0}" != "1" ]; then
    SUMMARY+=("SKIP  $base (수동/위험 — RUN_INTERACTIVE=1로 포함)"); skip=$((skip+1)); continue; fi

  echo; echo "###### 실행: $f ######"
  case "$f" in
    *.sh) bash "$f";;
    *.py) python3 "$f";;
  esac
  rc=$?
  case "$rc" in
    0) SUMMARY+=("PASS  $base"); pass=$((pass+1));;
    2) SUMMARY+=("INCON $base"); inc=$((inc+1));;
    *) SUMMARY+=("FAIL  $base"); fail=$((fail+1));;
  esac
done

echo; echo "============================================================"
echo " 요약 (PASS=$pass  FAIL=$fail  INCONCLUSIVE=$inc  SKIP=$skip)"
echo "------------------------------------------------------------"
for line in "${SUMMARY[@]}"; do echo "  $line"; done
echo "============================================================"
[ "$fail" -eq 0 ] && exit 0 || exit 1
