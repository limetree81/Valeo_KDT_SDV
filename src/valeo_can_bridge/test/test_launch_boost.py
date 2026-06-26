"""런치부스트(launch_boost_mmps) 단위테스트 — 정지마찰 깨기, 안전 게이팅.

근거: bag142126 — LANE_FOLLOW서 cmd>0인데 wheel~0가 최장 8.2s(저속 PWM이 정지마찰 못 깸).
★안전 핵심: cmd>=go_min(상류가 '가라'=무장애물)일 때만 부스트. 정지 의도(cmd<go_min)면 절대 안 함.
"""
from valeo_can_bridge.can_bridge_node import launch_boost_mmps

# 공통: go_min 50mmps(0.05m/s), stall 0.05m/s, persist 0.3s, on 1.5s, cooldown 0.5s, boost 1500mmps
KW = dict(enable=True, go_min_mmps=50.0, stall_speed_mps=0.05,
          persist_s=0.3, max_s=1.5, cooldown_s=0.5, boost_mmps=1500.0)


def test_boost_when_commanded_but_stalled():
    # cmd 1000(가라), 휠 0(정지), stall 0.5s(persist 넘김) → 부스트 1500
    assert launch_boost_mmps(1000.0, 0.0, 0.5, **KW) == 1500.0


def test_no_boost_before_persist():
    # stall 0.1s < persist 0.3 → 아직 부스트 안 함
    assert launch_boost_mmps(1000.0, 0.0, 0.1, **KW) == 1000.0


def test_no_boost_during_cooldown():
    # 주기=on1.5+cooldown0.5=2.0. stall 2.0s → 위상 (2.0-0.3)%2.0=1.7 ≥1.5 → cooldown(쉼) → 부스트 안 함
    assert launch_boost_mmps(1000.0, 0.0, 2.0, **KW) == 1000.0


def test_boost_retries_after_cooldown():
    # 단발 포기 금지: cooldown 끝나면 다음 펄스서 재시도. stall 2.6s → 위상 (2.6-0.3)%2.0=0.3 <1.5 → 부스트
    assert launch_boost_mmps(1000.0, 0.0, 2.6, **KW) == 1500.0


def test_boost_persists_indefinitely_until_moving():
    # 휠이 계속 0이면(발로 안 밀면) 오래 멈춰 있어도 펄스 재시도 지속. stall 10.3s → 위상 0.0 → 부스트
    assert launch_boost_mmps(1000.0, 0.0, 10.3, **KW) == 1500.0


def test_no_boost_when_moving():
    # 휠 0.3m/s(움직임>stall) → 부스트 불필요
    assert launch_boost_mmps(1000.0, 0.3, 0.5, **KW) == 1000.0


def test_no_boost_when_stop_commanded():
    # ★안전: cmd 0(정지 의도) → stall이어도 절대 부스트 안 함(estop/timeout/장애물정지 케이스)
    assert launch_boost_mmps(0.0, 0.0, 0.5, **KW) == 0.0


def test_no_boost_when_disabled():
    kw = dict(KW); kw["enable"] = False
    assert launch_boost_mmps(1000.0, 0.0, 0.5, **kw) == 1000.0


def test_boost_keeps_cmd_if_already_higher():
    # cmd가 이미 부스트보다 크면 cmd 유지(max)
    assert launch_boost_mmps(2000.0, 0.0, 0.5, **KW) == 2000.0


def test_boost_preserves_reverse_sign():
    # 후진 명령(-1000)도 정지마찰 깨야 → -1500
    assert launch_boost_mmps(-1000.0, 0.0, 0.5, **KW) == -1500.0
