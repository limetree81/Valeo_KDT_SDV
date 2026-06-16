# CLAUDE.md — ~/ros2_ws 작업 규칙

이 워크스페이스(`~/ros2_ws`)에서 작업할 때의 규칙. 팀 공용 지침
(`~/team-guide` / `~/CLAUDE.md`)을 보완하며, 충돌 시 공용 지침의 절대 규칙이 우선한다.

## 영구 규칙: 매 작업 후 worklog + eng-note 작성

코드·설정을 바꾸는 작업을 한 번 끝낼 때마다, 아래 한 파일을 남긴다:

`~/reports/eng-notes/YYYY-MM-DD_제목.md`

(과정 기록은 `~/team-guide`가 아니라 `~/reports/`에 둔다 — team-guide는 권위 있는 현재 자료만 유지. 진실 우선순위·권위 자료 정의는 `~/CLAUDE.md` 참조.)

내용에 다음을 포함한다:
- **worklog**: 한 일 / 건드린 파일 / 실행한 명령 / 내린 결정(과 이유) / 테스트 수치 / 남은 것
- **eng-note**: 설계 근거 / 검증 수치 / 솔직한 한계(못 한 것·미검증·추정)

원칙:
- 측정 안 된 값·완료율을 지어내지 않는다. 못 끝낸 건 "미완"으로 명시한다.
- 다른 팀원 파일을 바꿔야 하면, 바꾸지 말고 필요한 변경 사양을 worklog에 적어 인계한다.
- SIL 검증과 실차 동작을 구분해 적는다(SIL 통과 ≠ 실차 동작).

`~/valeo_system_ws`에서 작업하는 경우 거기 `CLAUDE.md`에도 동일 규칙을 둔다.

## 고정 인터페이스 규약 (제어·FSM 체인 — 임의 변경 금지)

FSM↔게이트↔제어↔CAN 업링크 사이 토픽 계약(/current_mode 게이팅, /obstacle_stop_active,
/fail_safe_event→0x1FF 등)은 `~/team-guide/docs/decisions/2026-06-10_fsm-control-interface.md`가
정본이다. 이 체인을 건드리기 전에 반드시 읽고, 계약을 바꾸려면 코드와 그 문서를 함께 갱신한다.
