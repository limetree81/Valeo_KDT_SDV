# 형상관리 · 시험기록 · 추적성 규칙

이 문서는 "차에 올라가는 건 전부 버전으로 관리하고, 모든 결과는 빌드+설정+보정으로
되짚을 수 있게 한다"는 한 가지 규율을 위한 것이다. 핵심은 산출물의 모양이 아니라
규율이다. 폴더 구조를 흉내 내는 게 목적이 아니라, 데모와 그 뒤 검증에서 "이 수치가
어디서 나왔나"를 항상 답할 수 있게 하는 것이 목적이다.

## 네 가지 축

| 축 | 무엇 | 어디 | 성격 |
|---|---|---|---|
| **config (튜닝)** | 우리가 고른 설정값 (lookahead, gain, 임계값) | `~/ros2_ws/config/common.yaml` (런타임 정본), `config/*.yaml` 스냅샷 | 깃으로 버전관리되는 값의 원본 |
| **calibration (측정)** | 자로 잰 물리값 (엔코더 스케일, 카메라 초점) | `calibration/<vehicle_id>/<항목>_<날짜>.yaml` | 차량·날짜 단위 별도 버전 산출물 |
| **test log (관찰)** | 런마다 무엇을 봤고 무엇을 정했나 | `docs/test_log_template.md` 양식 | 시점 기록, 덮어쓰지 않음 |
| **provenance (추적)** | 이 런이 어느 빌드·설정·보정에서 나왔나 | `tools/run_provenance.py` → 사이드카 json/파일명 | 런 단위 메타 |

## config = 값의 원본 (깃)

- 런타임 정본은 `~/ros2_ws/config/common.yaml` 하나다(+ `sim.yaml`/`hw.yaml` 오버레이).
  편집 후 재빌드 없이 다시 launch 하면 적용되도록 설계돼 있다.
- `config/localization.yaml`, `config/perception.yaml`, `config/control.yaml` 은
  **읽기 전용 스냅샷(문서)**이다. 코드는 아직 이 파일들을 읽지 않는다. 모듈별로
  흩어진 현재 값을 한 장으로 보기 위한 것이며, 각 값에 코드 출처(파일:줄)를 달았다.
  - 코드가 이 yaml들을 직접 읽도록 하는 리팩터는 **데모 후**. `TODO(post-demo)`.

## calibration = 별도 버전 산출물

- "측정된 물리값"이라 튜닝과 분리한다. 규칙은 `calibration/README.md`.
- 세션·장소마다 드리프트하므로, 현장에서 재측정하면 **새 날짜 파일**로 남긴다
  (덮어쓰지 않는다 = 새 보정셋 버전).
- 현재 `vehicle_id` 가 코드/DBC에 없어 `valeo-cart-01` placeholder를 쓴다.
  실 식별자 확정 시 교체. `TODO(verify)`.

## test log = 관찰 기록

- 런마다 한 줄: 날짜 · 빌드 · 보정셋 · 시나리오 · 지표 · 관찰 · 결정.
- 측정 안 된 수치·가짜 완료율을 적지 않는다. SIL / 단위테스트 / 실HW / 미검증 /
  코드없음 을 구분해 적는다.

## provenance = 런 추적

- `tools/run_provenance.py` 가 `build`(git describe --tags, 태그 없으면 short sha로
  폴백) · git sha · config ref · 활성 보정셋 · run_id · scenario 를 모아 준다.
- rosbag/로그 옆 `*.provenance.json` 사이드카로 남기거나, 파일명 스탬프로 쓴다.
- 텔레메트리에 실어 UI·녹화에 찍는 건 **옵션(기본 OFF)** —
  `tools/provenance_telemetry_OPTIONAL.md`, 머지 여부는 K 결정.

## change freeze = 데모 전 동결 · 태그

- 데모 직전 설정·코드를 **동결(freeze)**하고 git **태그**를 찍는다. 이후 변경은
  태그에서 분기. 그래야 데모에서 나온 모든 영상·KPI가 한 태그로 추적된다.
- **이번 작업에서는 freeze/태그를 하지 않았다.** 동결 시점은 팀이 정한다.
  (태그를 찍으면 `run_provenance` 의 `build` 가 short sha 대신 태그명으로 바뀐다.)
