# Valeo 자율주행 — 통합 시스템 레이어 (`ros2_ws` / 패키지 `valeo_system`)

문서(`~/team-guide/docs`) 기반으로 전체 파이프라인을 한 번에 기동하는 **통합 레이어**다.
`ros2_ws`의 기존 컴포넌트 노드들을 그대로 묶어 띄우고(수정·삭제 없음), 문서에 정의됐으나
없던 게이트 노드만 `valeo_system` 패키지에 새로 채웠다. 사람이 결정·조정해야 하는 값은
**설정 파일 3종**(`config/common.yaml` + `sim.yaml`/`hw.yaml`)에 모았다.

작성: 2026-06-09 (설정 분리 2026-06-10, `valeo_system_ws`→`ros2_ws` 통합 2026-06-10) / 대상: Jetson Orin Nano, ROS2 Humble / 상태: SIL 검증 완료, 실차 미검증.

---

## 1. 무엇을 만들었나

- **기존 코드 재사용**: 같은 `ros2_ws`의 기존 실행파일
  (can_bridge·can_uplink·ui_command·jetson_telemetry·behavior_fsm, hd_path·hd_map_viz,
  pure_pursuit·sil_vehicle_sim, lidar_clusterer·occupancy_grid, yolo26_detector·camera_node,
  sllidar, valeo_odom_bridge GPS/EKF)를 그대로 띄운다. **기존 파일은 한 줄도 수정/삭제하지 않았다.**
- **통합 패키지 `valeo_system`** (`ros2_ws/src/valeo_system`):
  - `config/common.yaml`(+`sim.yaml`/`hw.yaml`) — 분리 중앙 설정 (사람 결정값 전부).
  - `launch/system_sil.launch.py` — SIL 마스터 런치(하드웨어 불요, 검증 완료).
  - `launch/system.launch.py` — 실차 마스터 런치(전체 스택).
  - 빠졌던 게이트 노드(아래 §4).

## 2. 아키텍처 (navigation-pivot 반영)

`docs/04_navigation-pivot.md`의 전환 후 구조 — 비전 차선추종 + HD 차로 중심선 기준경로 +
융합 위치추정(휠·IMU·GPS EKF). **Nav2 자유공간 플래너는 쓰지 않는다**(중심선 추종+목적지 정지).

```
sensors:      sllidar(/scan)  camera_node(/image_raw)  GPS(ubx_fix->gps_enu->/odometry/gps)
localization: can_bridge_node(/wheel/odom,/imu/data, 0x010 TX) + ekf_local(odom→base) + ekf_global(map→odom,GPS)
perception:   yolo26_detector(/detections) ─adapter→ int+latency
              lidar_clusterer(/lidar_obstacles PointCloud2 +markers)  occupancy_grid(/occupancy_grid)
planning:     hd_path_node(/reference_path, /route_progress)         [hd_map_enabled 게이트]
control:      pure_pursuit_node(/path_tracker/cmd, /path_error) → can_bridge_node(0x010)
safety:       behavior_fsm_node(/current_mode,/behavior_state,/fail_safe_event)  edge_optimizer(/model_mode)
vision lane:  lane_fusion_node(/lane/center_deviation)
telemetry:    can_uplink(0x100~0x10D)  ui_command(0x200/0x201→/goal_pose)  jetson_telemetry  kpi_logger(CSV)  rear_monitor(/rear_event)
```

## 3. 중앙 설정 — 시뮬/하드웨어 분리 (`common.yaml` + `sim.yaml`/`hw.yaml`)

설정은 세 파일로 나뉜다. 런치가 절대경로를 직접 읽으므로 **편집 후 재빌드 불필요**.

| 파일 | 역할 |
| --- | --- |
| `config/common.yaml` | 시뮬·하드웨어가 **공유하는 모든 값**(완전한 베이스). 공유값은 여기 한 곳만 고치면 둘 다 반영 |
| `config/sim.yaml` | **시뮬일 때만 다른 값**(common 위에 덮어씀). 예: `can_interface: virtual`, 시뮬 시작 자세 |
| `config/hw.yaml` | **하드웨어일 때만 다른 값**. 예: `can_interface: socketcan`, GPS/LiDAR 포트, CAN 채널, datum |

병합 규칙 — 런치가 `common` 을 읽고 모드 파일을 그 위에 덮어쓴다:
```
system_sil.launch.py  ->  common.yaml + sim.yaml
system.launch.py      ->  common.yaml + hw.yaml
```
모드 파일을 바꾸려면 `config:=<경로>`, 베이스를 바꾸려면 `common:=<경로>` 런치 인자를 쓴다.

값 표기: `[확인필요]`(실측/협의), `[문서고정]`(docs 값, 변경 금지), `[환경]`(하드웨어/네트워크),
`[모드분리]`(시뮬/하드웨어가 다른 값 — sim/hw.yaml에서 덮어씀). 주요 항목: 축거·최대조향·윤거
(실측 필요), CAN 인터페이스/채널/E-Stop 송신자, EKF 모드·GPS 포트·자기편차·datum, HD 맵
on/off·route·오프셋, DBSCAN/점유그리드(문서고정), 차선 UDP 포맷·환산(Pi5 미확인), FSM/edge
임계(문서고정), KPI 로그 경로 등. 파일 안 주석에 근거 문서·절번호 명시.

## 4. 새로 만든 노드 (문서에 있으나 코드가 없던 것)

| 노드 | 토픽 | 역할 | 미확정(확인필요) |
| --- | --- | --- | --- |
| `lane_fusion_node` | UDP 9001/9002 → `/lane/center_deviation` | Pi5 좌/우 차선편차 융합 | Pi5 패킷 포맷·px→m 환산(기본 0=무효, 제어 안흔듦) |
| `edge_optimizer_node` | `/system_metrics`+`/jetson/system` → `/model_mode` | GPU·지연 기반 모델모드 힌트(§3.5.1) | yolo가 /model_mode 구독해 .engine swap 연결(장현근) |
| `kpi_logger_node` | 핵심 KPI 구독 → CSV | rosbag2/CSV 로깅 | 어떤 KPI 더 남길지(김세현). 미측정값은 빈칸(지어내지 않음) |
| `rear_monitor_node` | UDP 9003 → `/rear_event` | Pi5 후방 이벤트 | Pi5 패킷 포맷 |
| `perception_adapter_node` | `/detections`(F32MA) → int+latency | yolo↔소비자 타입 불일치 글루 | 근본은 yolo·소비자 인터페이스 정렬(장현근↔송승민) |

`perception_adapter`가 필요한 이유: `yolo26_detector`는 `/detections`·`/system_metrics`를
`Float32MultiArray`로 내는데 `can_uplink`/`behavior_fsm`/`edge_optimizer`는
`Int32MultiArray`/`Float32`를 기대한다(같은 토픽명·다른 타입이라 DDS 미연결). 기존 코드를
고치지 않으려고 어댑터가 다른 토픽명으로 재발행하고 런치가 소비자 구독을 remap한다.

## 5. 빌드

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build            # valeo_system 포함 전체 (또는 --packages-select valeo_system)
source install/setup.bash
```

## 6. 실행

### SIL (하드웨어 불요 — 검증된 경로)
```bash
ros2 launch valeo_system system_sil.launch.py
#   common+sim 병합. 다른 모드 오버레이로:  config:=/path/to.yaml  (베이스는 common:=)
```
sil_vehicle_sim이 `/ego_pose`를 만들어 hd_path→pure_pursuit→sim 루프가 돌고, 텔레메트리·KPI가
함께 동작한다. (실 /scan·/image_raw가 없으므로 perception 노드는 SIL 런치에서 제외.)

### 실차 (전체 스택)
```bash
# config/hw.yaml에서 포트/채널/datum 등을 환경에 맞춘 뒤(can_interface는 이미 socketcan):
ros2 launch valeo_system system.launch.py
```
사전: CAN 인터페이스(`sudo ip link set can1 up type can bitrate 500000` — 모든 CAN은 단일 버스 can1), LiDAR/카메라/GPS
연결, `~/ros2_ws/maps/testarea_all_enu.json`. **실차 검증은 미수행** — 하드웨어에서 단계적으로 확인할 것.

## 7. 테스트

```bash
# 설정-런치 키 드리프트 가드 (ROS 불요)
cd ~/ros2_ws
PYTHONPATH="$PWD/src/valeo_system:$PYTHONPATH" python3 -m pytest src/valeo_system/test/ -q   # 6 passed

# SIL 통합 스모크 (자동): 16초 실행 뒤 죽은 프로세스 0·route 생성·KPI CSV 적재 확인
timeout 16 ros2 launch valeo_system system_sil.launch.py
ls -t ~/valeo_kpi_logs/*.csv | head -1     # route_progress 단조 증가, path_error≈0 확인
```

검증 결과(2026-06-09 SIL): 13노드 기동·**죽은 프로세스 0**, hd_path route 78정점·15.4m,
route_progress 0.05→0.47→0.88 단조 증가, path_error≈0, KPI CSV 28행(미측정 지연/모드는 빈칸).

## 8. 사람이 풀어야 할 핵심 결정 (config에서 조정)

- **축거·최대조향·윤거 실측** (`wheelbase_m`/`max_steer_deg`/`wheel_track_m`) — 하드웨어 주행 전 필수.
- **HD 맵 go/no-go** (`hd_map_enabled`) 및 route/오프셋 — Tier3 게이팅.
- **0x010 E-Stop 단일 송신자** (`estop_sender`) — 송승민.
- **CAN 채널/인터페이스** (`can_*`) — 실차 socketcan/채널.
- **GPS datum·자기편차** (`datum_*`/`magnetic_declination_deg`) — ENU 정합.
- **차선 UDP 포맷·환산** (`lane_*`) — Pi5 담당과 확정(미확정 시 차선보정 OFF 유지).
- **camera_node 파라미터** — 기존 노드가 하드코딩이라 config 값 미반영, 장현근이 처리.

## 9. 실차 "자율주행"까지 부족한 것 (config로 안 되는 것)

**config만 채운다고 스스로 주행하지 않는다.** SIL은 "소프트웨어 배선이 도는지"까지만
증명했고(완벽한 가짜 sim이 위치를 만들어 줌), 실제 자율주행에는 다음이 더 필요하다.

### (a) 소프트웨어 연결 — 일부는 채움, 일부는 결정 대기
- **/ego_pose 브리지** — *채움.* 실차엔 /ego_pose 발행자가 없어 루프가 안 닫혔다. EKF
  Odometry→PoseStamped 변환 노드(`odom_to_ego_node`)를 추가해 실차 런치에 넣었다.
  단 **프레임 정합(EKF map ↔ hd_path 로컬 오프셋, datum)** 은 별개 미해결 과제다.
- **장애물 → 정지/회피 — 미연결.** `/lidar_obstacles` 구독자가 0이고 behavior_fsm은
  장애물 입력 소스가 없어 LANE_FOLLOW에 고정된다. 피벗 Tier1 "LiDAR 장애물 정지"가
  실제로는 동작하지 않는다. 장애물→behavior_fsm/제어 연결은 인지팀과 인터페이스 확정 필요.
- **차선 추종 — inert.** lane_fusion은 Pi5 UDP 패킷·px→m 환산(기본 0)이 미보정이고
  use_lane_correction=false라 조향에 반영되지 않는다. 피벗의 "등뼈"인 비전 차선추종이
  실제로는 비활성이다. Pi5 패킷 포맷·캘리브레이션 확정 후 활성화 필요.

### (b) 하드웨어·외부 모듈 — 이 워크스페이스 밖
- CAN 하드웨어(CANable, 단일 버스 can1) — project-status상 can1 인터페이스조차 미존재.
- STM32 펌웨어(별도 MCU) — 0x010을 받아 실제 모터/서보 구동. 미확인.
- Pi5 차선/후방 노드(별도 머신) — UDP 송신측이 있어야 lane_fusion/rear_monitor가 받는다.
- 실 LiDAR/카메라/GPS 연결, yolo `.engine` 모델 파일·TensorRT.

### (c) 실측·검증 — 안전 직결
- 축거·최대조향·윤거 **실측 안 됨**(placeholder) — 조향 기하가 틀린 채로는 실주행 금지.
- GPS datum·자기편차·ENU 정합 미검증. 실 CAN 버스로 텔레메트리 미검증.

### 결론
- **바로 테스트 가능한 것**: SIL 스모크(`system_sil.launch.py`) — 계획·제어·텔레메트리 루프와
  KPI 로깅이 도는지. 이미 통과.
- **바로 안 되는 것**: 실차 자율주행. (a) 장애물·차선 연결 + (b) 하드웨어/외부 + (c) 실측이
  갖춰져야 하며, 그 전까지는 단계적 브링업(센서→위치추정→정지안전→저속 추종)으로 검증해야 한다.

## 10. 경계 / 원칙 준수

- `~/ros2_ws`·`~/team-guide`의 **기존 파일은 수정·삭제하지 않았다**(오버레이 재사용 + 신규 패키지만 추가).
- **측정 안 된 KPI·값은 지어내지 않았다** — 미측정은 빈칸/`확인필요`로 표기.
- 중복 구현 대신 기존 실행파일 재사용, 수정이 필요한 곳(타입 불일치)은 **새 어댑터 노드**로 해결.
