"""Fuse the two side-camera lane distances into ONE signed lateral error.

Each side camera sends the perpendicular distance (mm) from the car to its own
lane line, calibrated so a CENTERED car reads `centered_distance_mm` (~1190 mm =
119 cm). The lanes are dashed and staggered, so at any instant zero, one, or both
cameras may carry a valid reading (confidence >= min_conf). This class turns
whatever is fresh+valid into a single control signal.

Sign convention (consistent regardless of which camera(s) are valid):
    delta_mm > 0  => the car is shifted toward the RIGHT line (drifted right)
    delta_mm < 0  => shifted toward the LEFT line
    delta_mm = 0  => centered

The two distances move in OPPOSITE directions for the same drift (drift right =>
right_dist shrinks, left_dist grows), so the per-source formulas are:
    both valid : delta = (left_dist - right_dist) / 2     # common-mode cancels
    left  only : delta = left_dist  - centered
    right only : delta = centered   - right_dist
    neither    : HOLD the last delta until hold_timeout_ms elapses, then INVALID.

Two time windows (both in ms on the CONSUMER's clock = packet arrival time, NOT
the sender's t_ms which is per-process and not comparable across cameras):
  * stale_after_ms : a camera reading counts as a CURRENT measurement only if it
                     arrived within this window (tolerate ~1-2 dropped packets).
  * hold_timeout_ms: after the last fresh fusion, keep emitting the held delta
                     (marked not-valid) for this long to ride through brief
                     both-in-gap dropouts; then report "none". Must be larger
                     than stale_after_ms or the hold state never triggers.
"""

CAM_LEFT = 0
CAM_RIGHT = 1


class FusionResult:
    """One fused estimate. `valid` False means do not steer on this."""
    __slots__ = ("delta_mm", "source", "valid", "left_mm", "right_mm", "age_ms")

    def __init__(self, delta_mm, source, valid, left_mm, right_mm, age_ms):
        self.delta_mm = delta_mm      # signed lateral error (mm), +right; None if no estimate
        self.source = source          # "both" | "left" | "right" | "hold" | "none"
        self.valid = valid            # True only for a fresh measurement (both/left/right)
        self.left_mm = left_mm        # latest fresh left distance used, or None
        self.right_mm = right_mm      # latest fresh right distance used, or None
        self.age_ms = age_ms          # ms since the held estimate was produced (hold/none)

    def __repr__(self):
        d = "none" if self.delta_mm is None else f"{self.delta_mm:+.0f}mm"
        return (f"FusionResult(delta={d} src={self.source} valid={self.valid} "
                f"L={self.left_mm} R={self.right_mm} age={self.age_ms:.0f}ms)")


class LaneFusion:
    def __init__(self, centered_distance_mm=1190.0, min_conf=60,
                 stale_after_ms=120.0, hold_timeout_ms=300.0,
                 max_lateral_speed_mmps=1500.0, single_side_max_dev_mm=600.0):
        self.centered = float(centered_distance_mm)
        # 단측(left/right만) 편차 절대 클램프(mm). both는 (L-R)/2로 공통 바이어스가 상쇄돼
        # 강건하지만, 단측은 |delta|=|line_dist-centered|라 검출선이 멀거나(곡선·차로폭변화·오검출)
        # centered 보정이 한쪽과 안 맞으면 발산한다(bag171318: 78%가 단측, max 1.06m=1.3m급 쓰레기).
        # 차로 반폭 넘는 단측값은 비현실(이미 선 넘음)이라 클램프. 0이면 비활성. both/hold엔 미적용.
        self.single_side_max_dev_mm = float(single_side_max_dev_mm)
        self.min_conf = int(min_conf)
        self.stale_after_ms = float(stale_after_ms)
        self.hold_timeout_ms = float(hold_timeout_ms)
        # Slew-rate limit: the car cannot move sideways faster than this, so a
        # fresh estimate may differ from the last by at most speed*dt. This clamps
        # one-frame glitches (a yellow tactile patch glinting in at an off value
        # that the per-frame geometry gates couldn't reject) to a small step,
        # which snaps back when the real line returns. 0 disables.
        self.max_lateral_speed_mmps = float(max_lateral_speed_mmps)
        # camera_id -> (distance_mm, conf, arrival_ms)
        self._last = {CAM_LEFT: None, CAM_RIGHT: None}
        self._held_delta = None
        self._held_t = None

    def update(self, camera_id, distance_mm, conf, now_ms):
        """Feed one received packet (left/right only; rear is ignored)."""
        if camera_id in (CAM_LEFT, CAM_RIGHT):
            self._last[camera_id] = (float(distance_mm), int(conf), float(now_ms))

    def _fresh(self, cam, now_ms):
        v = self._last[cam]
        if v is None:
            return None
        dist, conf, t = v
        if conf < self.min_conf:
            return None
        if now_ms - t > self.stale_after_ms:
            return None
        return dist

    def estimate(self, now_ms):
        """Return a FusionResult for the current instant."""
        L = self._fresh(CAM_LEFT, now_ms)
        R = self._fresh(CAM_RIGHT, now_ms)
        c = self.centered

        if L is not None and R is not None:
            delta = (L - R) / 2.0
            source = "both"
        elif L is not None:
            delta = L - c
            source = "left"
        elif R is not None:
            delta = c - R
            source = "right"
        else:
            # nothing fresh: hold the last estimate for a grace window
            if (self._held_delta is not None and
                    now_ms - self._held_t <= self.hold_timeout_ms):
                return FusionResult(self._held_delta, "hold", False, None, None,
                                    now_ms - self._held_t)
            return FusionResult(None, "none", False, None, None,
                                0.0 if self._held_t is None else now_ms - self._held_t)

        # 단측 발산 클램프(여기 도달 = source가 both/left/right로 확정, none은 위에서 return).
        # both는 (L-R)/2로 공통성분 상쇄돼 강건하나 단측은 절대거리 기반이라 검출선이 멀거나
        # 한쪽 centered 보정 불일치 시 차로 반폭을 넘는 쓰레기값(1m+)을 낸다 → 차로 반폭으로
        # 클램프(이미 선 넘는 값은 비현실). both엔 미적용(강건).
        if source in ("left", "right") and self.single_side_max_dev_mm > 0.0:
            m = self.single_side_max_dev_mm
            if delta > m:
                delta = m
            elif delta < -m:
                delta = -m

        # slew-rate limit against one-frame glitches (off-distance yellow that the
        # per-frame gates let through). Only applies while the last estimate is
        # still recent; after a long gap, allowed grows with dt and won't fight a
        # legitimately different new reading.
        dt = now_ms - self._held_t if self._held_t is not None else None
        if (self.max_lateral_speed_mmps > 0 and self._held_delta is not None and
                dt is not None and 0 < dt <= self.hold_timeout_ms):
            allowed = self.max_lateral_speed_mmps * dt / 1000.0
            lo, hi = self._held_delta - allowed, self._held_delta + allowed
            if delta < lo:
                delta = lo
            elif delta > hi:
                delta = hi

        self._held_delta = delta
        self._held_t = now_ms
        return FusionResult(delta, source, True, L, R, 0.0)


if __name__ == "__main__":
    # self-test of the sign convention + freshness/hold/fallback
    t = 1000.0
    f = LaneFusion(1190, min_conf=60, stale_after_ms=120, hold_timeout_ms=300)
    f.update(CAM_LEFT, 1190, 200, t); f.update(CAM_RIGHT, 1190, 200, t)
    assert abs(f.estimate(t).delta_mm) < 1e-6, "centered -> 0"
    # car drifts right by 100mm: right shrinks, left grows
    f.update(CAM_LEFT, 1290, 200, t); f.update(CAM_RIGHT, 1090, 200, t)
    r = f.estimate(t); assert r.source == "both" and abs(r.delta_mm - 100) < 1e-6, r
    # one-sided agreement
    fr = LaneFusion(1190, 60, 120, 300); fr.update(CAM_RIGHT, 1090, 200, t)
    r = fr.estimate(t); assert r.source == "right" and abs(r.delta_mm - 100) < 1e-6, r
    fl = LaneFusion(1190, 60, 120, 300); fl.update(CAM_LEFT, 1290, 200, t)
    r = fl.estimate(t); assert r.source == "left" and abs(r.delta_mm - 100) < 1e-6, r
    # low conf is ignored entirely
    fc = LaneFusion(1190, 60, 120, 300); fc.update(CAM_RIGHT, 1090, 10, t)
    assert fc.estimate(t).source == "none", "low conf -> none"
    # freshness vs hold: fresh < 120ms, hold 120..300ms, none > 300ms
    assert fr.estimate(t + 50).source == "right", "still fresh"
    r = fr.estimate(t + 200); assert r.source == "hold" and not r.valid and \
        abs(r.delta_mm - 100) < 1e-6, r              # stale reading, held estimate
    r = fr.estimate(t + 400); assert r.source == "none" and r.delta_mm is None, r
    # slew-rate limit: a one-frame glitch to a far value is clamped, not followed
    fs = LaneFusion(1190, 60, 120, 300, max_lateral_speed_mmps=1500)
    tt = 2000.0
    fs.update(CAM_RIGHT, 1190, 200, tt)           # centered
    assert abs(fs.estimate(tt).delta_mm) < 1e-6
    fs.update(CAM_RIGHT, 690, 200, tt + 50)        # glitch: right says +500mm in 50ms
    g = fs.estimate(tt + 50)                        # allowed = 1500*0.05 = 75mm
    assert abs(g.delta_mm - 75) < 1e-6, g          # clamped to +75, not +500
    fs.update(CAM_RIGHT, 1190, 200, tt + 100)      # real line back -> snaps toward 0
    assert abs(fs.estimate(tt + 100).delta_mm) <= 75 + 1e-6
    print("lane_fusion.py OK (sign + freshness/hold/fallback + slew-limit verified)")
