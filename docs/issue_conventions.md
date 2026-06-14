# 이슈 라벨 체계 & 발행 명령

이슈는 **component(어느 모듈)** + **severity(얼마나 급한가)** 두 라벨을 단다.

## 라벨

| 분류 | 라벨 | 의미 |
|---|---|---|
| component | `측위` | 위치추정 / EKF / GPS / datum |
| component | `인식` | YOLO / 카메라 거리추정 / LiDAR |
| component | `제어` | Pure Pursuit / PID / 행동 FSM / 경로 |
| component | `통신` | CAN / DBC / 네트워크 / STM32 |
| severity | `blocker` | 데모를 막는다 — 최우선 |
| severity | `major` | 기능 저하, 데모는 가능 |
| severity | `minor` | 사소 / 개선 |

## 작성 예시

> 제목: `[측위][blocker] GPS 음영서 EKF 위치 0 고착`
> 본문: **증상** 무엇이 보이나 / **원인** 무엇 때문인가 / **조치** 무엇을 했나(또는
> 제안) / **검증수준** SIL·단위·실HW·미검증 / **담당** 누구.

## gh 미설치 — 아래 명령을 환경에서 직접 실행

> 이 환경에는 `gh` CLI가 없어 이슈를 자동 생성하지 못했다. `gh auth login` 후
> 아래를 실행하면 된다. `--assignee` 의 GitHub 사용자명은 미확인이라
> `<github-id:이름>` placeholder로 뒀다 — 실제 username으로 교체할 것. `TODO(verify)`.

### 라벨 생성

```bash
gh label create 측위    --color 1D76DB --description "위치추정/EKF/GPS/datum"
gh label create 인식    --color 0E8A16 --description "YOLO/카메라/LiDAR"
gh label create 제어    --color 5319E7 --description "PurePursuit/PID/FSM/경로"
gh label create 통신    --color FBCA04 --description "CAN/DBC/네트워크/STM32"
gh label create blocker --color B60205 --description "데모를 막음 — 최우선"
gh label create major   --color D93F0B --description "기능 저하, 데모는 가능"
gh label create minor   --color FEF2C0 --description "사소/개선"
```

### 이슈 3건

```bash
# 1) Closed — 담당 송승민(<github-id:송승민>)
gh issue create --title "[측위][blocker] GPS 음영서 EKF 위치 0 고착" \
  --label 측위 --label blocker \
  --body "증상: GPS 음영(건물 사이)에서 /odometry/global 위치가 0에 고착.
원인: 비정상 공분산(예: 1.84e13) 유입 → EKF gain 0 → 위치 갱신 멈춤.
조치(제안): 임계 초과 공분산을 '신뢰도 낮음' 대체값으로 치환(reject+replacement).
  ⚠️ 현재 코드(gps.py/ekf_*.yaml)에 미구현 — config/localization.yaml 제안 파라미터 참조.
검증수준: SIL/재현 관찰(test_log 6/12). 실차 미검증.
담당: 송승민"
# 위 이슈는 조치 검증 후 close:  gh issue close <번호> --comment "공분산 대체로 회복 확인(SIL)"

# 2) Closed — 담당 장현근(<github-id:장현근>)
gh issue create --title "[인식][major] 근거리 객체 거리 튐" \
  --label 인식 --label major \
  --body "증상: 근거리 객체 추정 거리가 튐.
원인: 단일 카메라 접지점 미관측 + 화면 가장자리 박스.
조치: 가장자리 무시(inf) + 가로폭/높이 3방식 최솟값 + 근거리는 LiDAR 거리.
검증수준: 실HW 관찰. 담당: 장현근"
# gh issue close <번호> --comment "가장자리 무시+최솟값+근거리 LiDAR로 안정화"

# 3) Open — 담당 금경훈(<github-id:금경훈>)
gh issue create --title "[제어][blocker] 주행 노드 재작성 미완·실차 미검증" \
  --label 제어 --label blocker \
  --body "증상: 주행(제어) 노드 재작성 미완. SIL은 돌지만 실차 미검증.
조치: 데모 전 실차 루프 검증 필요(Pure Pursuit + 회피 FSM).
검증수준: SIL 통과 / 실차 미검증. 담당: 금경훈
상태: Open"
```

## 현재 이슈 요약

| # | 제목 | 라벨 | 상태 | 담당 |
|---|---|---|---|---|
| 1 | GPS 음영서 EKF 위치 0 고착 | 측위·blocker | Closed | 송승민 |
| 2 | 근거리 객체 거리 튐 | 인식·major | Closed | 장현근 |
| 3 | 주행 노드 재작성 미완·실차 미검증 | 제어·blocker | **Open** | 금경훈 |
