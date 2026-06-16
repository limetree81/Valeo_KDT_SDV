#!/usr/bin/env bash
# [0-2] SIL 통합 루프 — 하드웨어 불요. 지금 실행 가능.
#   system_sil.launch을 잠깐 띄워 (1) 죽은 프로세스 0 (2) HD route 생성
#   (3) route_progress 단조 증가 (4) KPI CSV 적재 를 확인한다.
set -o pipefail
ID="0-2"; TITLE="SIL 통합 루프 (계획→제어→sim→텔레메트리)"
DUR="${SIL_DUR:-16}"
echo "============================================================"
echo "[$ID] $TITLE"
echo "------------------------------------------------------------"

source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null

fail() { echo "------------------------------------------------------------";
         echo "RESULT: FAIL"; echo "CODE  : $1"; echo "REASON: $2";
         [ -n "${3:-}" ] && echo "HINT  : $3"; echo "============================================================"; exit 1; }

LOG="$(mktemp)"
CFG="$(mktemp)"
ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/ros2_launch_logs}"
KPI_DIR="${KPI_LOG_DIR:-/tmp/valeo_kpi_logs}"
export ROS_LOG_DIR
mkdir -p "$ROS_LOG_DIR" "$KPI_DIR" || fail "ENV_DEPS" "임시 로그/KPI 디렉터리 생성 실패" "$ROS_LOG_DIR / $KPI_DIR"
cat > "$CFG" <<EOF
shared:
  run_mode: sim
  can_interface: virtual
  kpi_log_dir: "$KPI_DIR"
EOF
trap 'rm -f "$LOG" "$CFG"' EXIT

echo ">> system_sil.launch ${DUR}s 기동..."
timeout "$DUR" ros2 launch valeo_system system_sil.launch.py config:="$CFG" > "$LOG" 2>&1
rc=$?
echo "   (기동 종료)"

if [ "$rc" -ne 0 ] && [ "$rc" -ne 124 ]; then
  tail -40 "$LOG"
  fail "NODE_DOWN" "system_sil.launch가 제한시간 전에 종료됨(rc=$rc, 로그: $LOG)"
fi

died=$(grep -c "process has died" "$LOG")
echo ">> 죽은 프로세스: $died"
[ "$died" -ne 0 ] && { grep "process has died" "$LOG" | head; fail "NODE_DOWN" "$died개 노드가 죽음 (로그: $LOG)"; }

grep -q "route from .* route_link_ids" "$LOG" || fail "WIRING_GAP" "hd_path가 route를 만들지 못함 (HD맵/route_link_ids 확인)" "config/common.yaml map_path·route_link_ids"
echo ">> HD route 생성 확인"

CSV=$(ls -t "$KPI_DIR"/*.csv 2>/dev/null | head -1)
[ -z "$CSV" ] && fail "WIRING_GAP" "KPI CSV가 생성되지 않음 (kpi_logger 미동작)"
rows=$(wc -l < "$CSV")
echo ">> KPI CSV: $CSV ($rows 행)"
[ "$rows" -lt 3 ] && fail "ROS_NO_MSG" "KPI 행이 너무 적음 ($rows) — 루프가 데이터를 못 만듦"

# route_progress 단조 증가(첫/끝 비교): CSV 3번째 열, 빈칸 행은 제외
first=$(awk -F, 'NR>1 && $3 != "" {print $3; exit}' "$CSV")
last=$(awk -F, 'NR>1 && $3 != "" {v=$3} END{print v}' "$CSV")
echo ">> route_progress: 처음=$first  끝=$last"
if [ -z "$first" ] || [ -z "$last" ]; then
  fail "ROS_NO_MSG" "KPI CSV에 route_progress 값이 없음"
fi
awk -v a="$first" -v b="$last" 'BEGIN{exit !(b+0 > a+0)}' \
  || fail "VAL_RANGE" "route_progress가 증가하지 않음 (경로 추종 루프 미작동)"

echo "------------------------------------------------------------"
echo "RESULT: PASS"
echo "REASON: 죽은프로세스0·route생성·progress증가·KPI적재 확인"
echo "============================================================"
exit 0
