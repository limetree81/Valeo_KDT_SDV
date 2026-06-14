# calibration/ — 차량 + 날짜 단위 버전 산출물

**규칙 한 줄: 캘리브레이션(측정된 물리값) ≠ 튜닝(선택한 설정).**

- **캘리브레이션**은 자를 대고 잰 값이다 — 휠 엔코더 스케일, 카메라 초점/왜곡,
  장착 위치. 차량 한 대·측정 한 번에 고유하며, 측정해야만 알 수 있다.
  → 여기 `calibration/<vehicle_id>/<항목>_<YYYY-MM-DD>.yaml` 로 둔다.
- **튜닝**은 우리가 고른 설정이다 — lookahead, PID gain, 회피 오프셋, 임계값.
  → `config/` (런타임 정본은 `~/ros2_ws/config/common.yaml`) 에 둔다.

## 디렉터리 규칙

```
calibration/<vehicle_id>/encoder_<YYYY-MM-DD>.yaml   # 휠 오도메트리 스케일
calibration/<vehicle_id>/camera_<YYYY-MM-DD>.yaml    # intrinsics/extrinsics
```

- `<vehicle_id>` = 차량 식별자. **현재 코드/DBC에 차량 id가 없어 `valeo-cart-01`을
  placeholder로 쓴다. 실 식별자 확정 시 디렉터리명 교체. TODO(verify).**
- 날짜는 **측정한 날**. 세션·장소마다 드리프트하므로, 현장에서 재측정하면
  **덮어쓰지 말고 새 날짜 파일**로 남긴다 (= 새 보정셋 버전).

## 현재 파일

| 파일 | 상태 | 코드 정본 |
|---|---|---|
| `valeo-cart-01/encoder_2026-06-11.yaml` | 실측값 스냅샷 | `can_odom_bridge.py:16-17` |
| `valeo-cart-01/camera_TEMPLATE.yaml` | 템플릿(미측정) | `yolo26_detector.py:33` (focal만) |

> 이 yaml들은 현재 **문서(스냅샷)**다 — 코드는 아직 읽지 않는다. 코드가 보정셋
> 파일을 읽도록 하는 연결은 데모 후. TODO(post-demo).
