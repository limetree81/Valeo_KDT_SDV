# bringup_tests — 자율주행 브링업 테스트 스크립트

`docs/bringup-test-plan.md`의 단계별 검증을 **실행 가능한 스크립트**로 만든 것.
파일명 앞 번호(`단계-순번`)대로 위에서 아래로 실행한다. 각 스크립트는 표준 형식으로
**결과(PASS/FAIL/INCONCLUSIVE)와 실패 코드**를 출력한다.

## 실행

```bash
# 환경 source는 스크립트/러너가 알아서 한다.
cd ~/ros2_ws/bringup_tests

./run_all.sh            # 전체 순서대로 (블로킹/위험 테스트 제외)
./run_all.sh 0          # 0단계만
./run_all.sh 0 1 3      # 지정 단계만
RUN_INTERACTIVE=1 ./run_all.sh   # 1-6(액추에이션) 등 수동 테스트도 포함

# 개별 실행
python3 1-1_lidar_test.py
bash    0-2_sil_loop.sh
echo $?                 # 0=PASS 1=FAIL 2=INCONCLUSIVE
```

## 결과 읽는 법

각 테스트는 아래처럼 끝난다:
```
RESULT: FAIL
CODE  : ROS_NO_TOPIC
REASON: /scan 토픽 없음 — LiDAR 드라이버 미기동/미연결
HINT  : ros2 launch sllidar_ros2 sllidar_c1_launch.py
```
- **RESULT** PASS(0) / FAIL(1) / INCONCLUSIVE(2, 사람이 눈으로 확인해야 함)
- **CODE** 실패 요인 코드(아래 표) — "왜 실패했는지"를 한눈에
- **HINT** 다음에 무엇을 하면 되는지

### 실패 코드
| 코드 | 뜻 |
| --- | --- |
| ENV_NO_ROS / ENV_DEPS | ROS 환경 미설정 / 파이썬 의존 없음 |
| ROS_NO_TOPIC / ROS_NO_MSG / ROS_STALE | 토픽 없음 / 메시지 없음 / 끊김 |
| VAL_RANGE / VAL_RATE | 값 범위 벗어남 / 발행주기 미달 |
| CAN_NO_IFACE / CAN_NO_FRAMES | CAN 인터페이스 down / 프레임 없음 |
| WIRING_GAP | 파이프라인 미연결(발행만, 구독자 없음 등) |
| CFG_PROBLEM | 설정값 누락/비현실적 |
| NODE_DOWN | 기대 노드 죽음/미기동 |
| NEED_MANUAL | 자동 판정 불가 — 사람 확인 필요 |

## 스크립트 목록 (= 브링업 사다리)

| # | 파일 | 무엇을 | 지금 실행? |
| --- | --- | --- | --- |
| 0-1 | software_units.sh | 단위테스트(config 가드 + lidar_perception) | ✅ 가능 |
| 0-2 | sil_loop.sh | SIL 통합 루프(죽은프로세스0·route·progress·KPI) | ✅ 가능 |
| 1-1 | lidar_test.py | /scan 주기·거리 범위 | LiDAR 필요 |
| 1-2 | camera_yolo_test.py | /image_raw·/detections·추론지연 | 카메라 필요 |
| 1-3 | can_invehicle_test.py | can1 + /wheel/odom·/imu/data | CAN/STM32 필요 |
| 1-4 | can_outvehicle_test.py | can1 + 텔레메트리 프레임 | CAN 필요 |
| 1-5 | gps_test.py | /fix 측위 + ENU | GPS 필요 |
| 1-6 | stm32_safety_test.py | 액추에이션·워치독·E-Stop | ⚠ 수동/위험 |
| 2-1 | vehicle_params_test.py | 제원 실측값 설정 반영 | ✅ 가능 |
| 3-1 | localization_test.py | 이중 EKF + /ego_pose | 1-3/1-5 후 |
| 3-2 | frame_datum_test.py | map→base TF + datum 정합 | 위치추정 후 |
| 3-3 | slam_test.py | 오도메트리 기반 SLAM `/map` 생성 + TF 사슬(map→odom→base→laser) | `slam_launch` 기동 후 |
| 4-1 | obstacle_pipeline_test.py | 장애물 발행 **+ 구독자 연결** | 시스템 기동 후 |
| 4-2 | lane_test.py | 차선 편차 + 조향 반영 | Pi5 필요 |
| 4-3 | behavior_fsm_test.py | 운영모드 + 페일세이프 | 시스템 기동 후 |
| 5-1 | planning_control_test.py | reference_path + 제어 명령 타당성 | ✅ SIL서도 |
| 6-1 | drive_monitor.py | 저속 주행 라이브 안전 모니터 | 감독 주행 시 |

## 주의
- **1-6 / 6단계는 실제로 차가 움직인다.** 바퀴를 들거나, 사람이 E-Stop을 쥔 채로만.
- 3-x, 4-x, 5-1은 대상 시스템(`system_sil.launch`/`system.launch`)이 **떠 있는 상태**에서 실행한다.
- INCONCLUSIVE(코드 NEED_MANUAL)는 실패가 아니라 "사람이 눈으로 확인하라"는 뜻이다.
