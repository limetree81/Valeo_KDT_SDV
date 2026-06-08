# hd_planning (WIP / stub — SIL only, not hardware-verified, pending review)

HD 차로 중심선 기준 경로 발행 패키지. Tier 3(HD 차로 중심선 기준 경로),
`docs/04_navigation-pivot.md`. 하드웨어 없이(SIL) 검증된 스텁이며, 실제 ego
pose 토픽이 들어올 때만 동작한다.

## hd_path_node

ENU HD 맵(`maps/testarea_all_enu.json`)의 `centerline` 피처를 읽어, 현재 ego
pose와 goal을 경로 폴리라인에 최근접 투영한 구간을 `nav_msgs/Path`
(`/reference_path`)로 발행한다. 경로상 진행 거리는 `std_msgs/Float32`
(`/route_progress`)로 발행한다(후속 `0x104 Route_Progress` 소스용).

- 입력 맵 좌표는 이미 ENU 미터라 노드 내부 좌표 변환은 없다(항등).
- 토폴로지(fromnode/tonode)는 이 파일에 없어, `route_link_ids` 미지정 시
  fallback 체이닝은 끝점 근접 기반 best-effort다(로그로 명시).

### 토픽

| 방향 | 토픽 | 타입 |
|------|------|------|
| sub  | `/ego_pose` (파라미터) | `geometry_msgs/PoseStamped` |
| sub  | `/goal_pose` | `geometry_msgs/PoseStamped` (ui_command_node가 0x201에서 발행) |
| pub  | `/reference_path` | `nav_msgs/Path` |
| pub  | `/route_progress` | `std_msgs/Float32` |

### 파라미터

| 이름 | 기본값 | 근거 |
|------|--------|------|
| `map_path` | `~/maps/testarea_all_enu.json` | 맵이 워크스페이스 밖(~/maps)이라 편의 기본값 |
| `map_offset_xy` | `[0.0, 0.0]` | 지도→pose 프레임 상수 오프셋(ENU m). datum 확정 시 `enu_origin_wgs84 − datum`을 ENU 미터로. 0이면 원점 공유 |
| `route_link_ids` | `[]` | 정수 centerline id 순서 리스트. 비면 fallback 체이닝 |
| `chain_gap_threshold` | `1.0` | fallback 끝점 근접 임계(m). docs 수치 없음 → 파라미터 |
| `resample_spacing` | `0.2` | 리샘플 간격(m). docs 수치 없음. 저속 Pure Pursuit look-ahead 0.4~0.7m(`docs/modules/ros2-nav-slam.md`)보다 촘촘 |
| `ego_pose_topic` | `/ego_pose` | 아직 이 토픽 발행 노드 없음 → 들어올 때만 동작 |
| `frame_id` | `map` | REP-105 map 프레임(`docs/01_conventions.md`) |
| `publish_rate_hz` | `10.0` | 0x10D/0x104의 100ms(10Hz) 주기(`docs/02_can-interface.md`)에 맞춤 |

### route_link_ids 채우는 방법

`maps/testarea_all_enu.json`에서 `category=="centerline"` 피처의 정수 `id`를
주행 차로 순서대로 나열한다. 예:

```bash
ros2 run hd_planning hd_path_node --ros-args -p "route_link_ids:=[54874, 84921, 83485]"
```

지정하면 그 순서대로 이어붙이고(각 세그먼트 방향은 이어지는 끝점 기준 자동
정렬), 비우면 ego 시작점 최근접 centerline부터 goal 방향으로 best-effort
체이닝한다. 링크 토폴로지가 없으므로 가능하면 `route_link_ids`를 명시하는 것을
권장한다.

## 테스트 (하드웨어 없이)

`path_geometry`(순수 2D 기하)·`hd_map_io`(합성 JSON)에 대한 단위테스트:

```bash
cd src/hd_planning && python3 -m pytest test/ -q   # 23 passed
```

최근접 투영 / 슬라이싱 / 리샘플 간격 / route_link_ids 순서 연결 / fallback
체이닝 / map_offset 적용 / 빈·단일 경로 엣지케이스를 합성 입력으로 검증한다.

## 경계 / 미구현 (협의 필요)

- ego pose 발행 노드(`/ego_pose`)는 위치추정 담당(금경훈) 영역. 본 노드는 소비만.
- `map_offset_xy`의 실제 값은 위치추정 datum 확정 후 채운다(현재 0 = 항등).
- 교차로·분기 a1_node/a2_link 그래프 탐색은 미구현(현재 단일 회랑 가정).
- 하드웨어/실차 미검증. 리뷰 전까지 stub.
