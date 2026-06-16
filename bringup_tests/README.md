# bringup_tests — 자율주행 브링업 테스트 스크립트

`docs/bringup-test-plan.md`의 단계별 검증을 **실행 가능한 스크립트**로 만든 것.
파일명 앞 번호(`단계-순번`)대로 위에서 아래로 실행한다. 각 스크립트는 표준 형식으로
**결과(PASS/FAIL/INCONCLUSIVE)와 실패 코드**를 출력한다.

## 실행

```bash
# run_all.sh/run_menu.sh는 환경 source를 시도한다.
# 개별 python 실행 전에는 source를 직접 해두는 것을 권장한다.
cd ~/ros2_ws/bringup_tests

./run_all.sh            # 전체 순서대로 (블로킹/위험 테스트 제외)
./run_all.sh 0          # 0단계만
./run_all.sh 0 1 3      # 지정 단계만
RUN_INTERACTIVE=1 ./run_all.sh   # 1-6(액추에이션) 등 수동 테스트도 포함

./run_menu.sh           # 번호를 고르는 대화형 테스트 메뉴

# 개별 실행. 일부 테스트는 필요한 노드가 없으면 자동으로 띄운다.
python3 1-1_lidar_test.py
bash    0-2_sil_loop.sh
echo $?                 # 0=PASS 1=FAIL 2=INCONCLUSIVE
```

### 자동 실행 규칙

토픽 기반 테스트 중 일부는 기대 토픽이 없을 때 필요한 ROS 노드를 자동으로 실행한다. 이미 토픽이
발행 중이면 중복 실행하지 않고 기존 노드를 그대로 검사한다. 테스트가 직접 띄운 프로세스는 테스트
종료 시 함께 종료한다.

자동 실행 후에는 토픽 발견만으로 바로 판정하지 않고, 센서/브리지 warm-up을 감안해 최소 메시지
개수가 들어올 때까지 기다린다. 하드웨어 테스트는 장치별로 15~45초 정도 걸릴 수 있다.

자동 실행 대상:
- `1-1`: `/scan` 없으면 `sllidar_ros2 sllidar_c1_launch.py`
- `1-2`: `/image_raw` 없으면 `camera_node`, `/detections` 없으면 `yolo26_detector`
- `1-3`: `/wheel/odom` 없으면 `valeo_odom_bridge can_odom_bridge`
- `1-4`: CAN 프레임이 없으면 `can_uplink_node`를 자동 실행해 재확인
- `1-5`: `/fix` 없으면 `ubx_fix_bridge`, `/odometry/gps` 없으면 `gps_enu_bridge`
- `4-1`: `/scan` 없으면 LiDAR launch, `/lidar_obstacles` 없으면 `lidar_clusterer_node`
- `4-2`: `/lane/center_deviation` 없으면 `lane_fusion_node`
- `4-3`: `/current_mode` 없으면 `behavior_fsm_node`

자동 실행은 노드 실행만 대신한다. LiDAR/GPS/카메라/CAN 같은 실제 장치 연결, CAN 인터페이스 UP,
YOLO 모델 로드, Pi5 UDP 송신, 장애물 토픽의 소비자 연결은 여전히 별도 조건이다.

## 결과 읽는 법

각 테스트는 아래처럼 끝난다:
```
RESULT: FAIL
CODE  : ROS_NO_TOPIC
REASON: sllidar_ros2 sllidar_c1_launch.py 자동 실행 후에도 /scan 토픽 없음
HINT  : LiDAR USB 전원/포트/권한, launch의 serial_port 설정 확인
```
- **RESULT** PASS(0) / FAIL(1) / INCONCLUSIVE(2, 사람이 눈으로 확인해야 함)
- **CODE** 실패 요인 코드(아래 표) — "왜 실패했는지"를 한눈에
- **HINT** 다음에 무엇을 하면 되는지. 여러 줄이면 위에서부터 순서대로 확인한다.

### 실패 코드
| 코드 | 뜻 |
| --- | --- |
| ENV_NO_ROS / ENV_DEPS | ROS 환경 미설정 / 파이썬 의존 없음 |
| ROS_NO_TOPIC / ROS_NO_MSG / ROS_STALE | 자동 실행 후에도 토픽 없음 / 메시지 없음 / 끊김 |
| VAL_RANGE / VAL_RATE | 값 범위 벗어남 / 발행주기 미달 |
| CAN_NO_IFACE / CAN_NO_FRAMES | CAN 인터페이스 down / 프레임 없음 |
| WIRING_GAP | 파이프라인 미연결(발행만, 구독자 없음 등) |
| CFG_PROBLEM | 설정값 누락/비현실적 |
| NODE_DOWN | 기대 노드 또는 테스트가 실행한 노드가 죽음 |
| NEED_MANUAL | 자동 판정 불가 — 사람 확인 필요 |

## 스크립트 목록 (= 브링업 사다리)

| # | 파일 | 무엇을 | 지금 실행? |
| --- | --- | --- | --- |
| 0-1 | software_units.sh | 단위테스트(config 가드 + lidar_perception) | ✅ 가능 |
| 0-2 | sil_loop.sh | SIL 통합 루프(죽은프로세스0·route·progress·KPI) | ✅ 가능 |
| 1-1 | lidar_test.py | /scan 주기·거리 범위 | LiDAR 필요, 노드 자동 |
| 1-2 | camera_yolo_test.py | /image_raw·/detections·추론지연 | 카메라/모델 필요, 노드 자동 |
| 1-3 | can_invehicle_test.py | can1 + valeo_odom_bridge `/wheel/odom`·`/imu/data` | CAN/STM32 필요, bridge 자동 |
| 1-4 | can_outvehicle_test.py | can1 + 텔레메트리 프레임 | CAN 필요, uplink 자동 |
| 1-5 | gps_test.py | /fix 측위 + ENU | GPS 필요, bridge 자동 |
| 1-6 | stm32_safety_test.py | 액추에이션·워치독·E-Stop | ⚠ 수동/위험 |
| 2-1 | vehicle_params_test.py | 제원 실측값 설정 반영 | ✅ 가능 |
| 3-1 | localization_test.py | 이중 EKF + /ego_pose | 1-3/1-5 후 |
| 3-2 | frame_datum_test.py | map→base TF + datum 정합 | 위치추정 후 |
| 3-3 | slam_test.py | 오도메트리 기반 SLAM `/map` 생성 + TF 사슬(map→odom→base→laser) | `slam_launch` 필요 |
| 4-1 | obstacle_pipeline_test.py | 장애물 발행 **+ 구독자 연결** | LiDAR/clusterer 자동, 소비자 필요 |
| 4-2 | lane_test.py | 차선 편차 + 조향 반영 | Pi5 필요, fusion 자동 |
| 4-3 | behavior_fsm_test.py | 운영모드 + 페일세이프 | FSM 자동, 전이는 수동 확인 |
| 5-1 | planning_control_test.py | reference_path + `/path_tracker/cmd_raw`→`/path_tracker/cmd` 게이트 | SIL/시스템 실행 필요 |
| 6-1 | drive_monitor.py | 저속 주행 라이브 안전 모니터 | 감독 주행 시 |

## 주의
- **1-6 / 6단계는 실제로 차가 움직인다.** 바퀴를 들거나, 사람이 E-Stop을 쥔 채로만.
- `3-x`, `5-1`은 대상 시스템(`system_sil.launch`/`system.launch`) 또는 위치추정/계획 노드 출력이 이미 있어야 한다.
- `4-1`은 LiDAR와 clusterer는 자동 실행하지만, 장애물을 실제 정지 로직으로 소비하는 노드가 없으면 `WIRING_GAP`으로 실패한다.
- INCONCLUSIVE(코드 NEED_MANUAL)는 실패가 아니라 "사람이 눈으로 확인하라"는 뜻이다.
