#!/usr/bin/env python3
"""회전 비교기 관측 bag 사후분석 (idea B 1단계 튜닝).

체크리스트 G 자동화: turn_state/yaw-rate/route_progress/ego_pose/reference_path를 정렬해
  1) 회전 onset 타이밍(실제 회전 vs TURN_DR 발행 지연)
  2) arm 적정성(route 전방 순헤딩변화 분포)
  3) yaw_rate_on 분리도(직진 vs 회전)
  4) ★드리프트 mistiming(TURN_DR 진입 물리위치 vs 실제 onset 위치 + DRIFT_WAIT 흡수)
  5) window/anchor(직전 정지선 accept 후 거리)
  6) 셀 카운트 + 오발동/미발동(TURN_DR↔실제회전 매칭)
  7) route_departure 이벤트 + 컨텍스트(behavior 면제 정상?)
를 계산해 출력한다.

사용:  source /opt/ros/*/setup.bash && source ~/ros2_ws/install/setup.bash
       python3 analyze_turn_obs.py <bagdir> [--yaw-on 7.0] [--arm 35.0] [--lookahead 12.0]

임계 기본값은 hd_path_node 파라미터와 동기(arm 35°, yaw_rate_on 7°/s).
순수 분석(노드 무관) — 노드가 못 미덥다고 가정하고 raw 신호로 재검증한다.
"""
import argparse
import glob
import math
import os
import sqlite3
import statistics
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return math.degrees(math.atan2(math.sin(math.radians(a)), math.cos(math.radians(a))))


def load_bag(bagdir):
    """topic -> list[(t_sec, msg)]. 없는 토픽은 빈 리스트."""
    dbs = glob.glob(os.path.join(bagdir, "*.db3"))
    if not dbs:
        sys.exit("no .db3 in %s" % bagdir)
    con = sqlite3.connect(dbs[0])
    cur = con.cursor()
    topics = {n: (i, t) for i, n, t in cur.execute("select id,name,type from topics")}
    out = {}
    for name, (tid, typ) in topics.items():
        try:
            M = get_message(typ)
        except Exception:
            continue
        rows = []
        for ts, data in cur.execute(
                "select timestamp,data from messages where topic_id=? order by timestamp", (tid,)):
            try:
                rows.append((ts / 1e9, deserialize_message(bytes(data), M)))
            except Exception:
                pass
        out[name] = rows
    con.close()
    return out


def intervals(stamped_bool):
    """[(t,bool)] -> [(start,end)] True 구간."""
    res = []
    st = None
    for t, b in stamped_bool:
        if b and st is None:
            st = t
        elif not b and st is not None:
            res.append((st, t))
            st = None
    if st is not None:
        res.append((st, stamped_bool[-1][0]))
    return res


def at_time(series, t):
    """series=[(t,val)] 정렬, t 이하 마지막 값(ZOH). 없으면 None."""
    lo, hi, best = 0, len(series) - 1, None
    while lo <= hi:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            best = series[mid][1]
            lo = mid + 1
        else:
            hi = mid - 1
    return best


def route_turn_ahead_deg(path_msg, lookahead_m):
    """reference_path 슬라이스 시작에서 lookahead_m 앞까지 순(net) 헤딩변화(deg).
    pose.orientation에 노드가 넣은 tangent를 그대로 읽는다(좌회전 +)."""
    ps = path_msg.poses
    if len(ps) < 2:
        return 0.0
    h0 = yaw_from_quat(ps[0].pose.orientation)
    acc = 0.0
    px, py = ps[0].pose.position.x, ps[0].pose.position.y
    target = None
    for p in ps[1:]:
        x, y = p.pose.position.x, p.pose.position.y
        acc += math.hypot(x - px, y - py)
        px, py = x, y
        if acc >= lookahead_m:
            target = p
            break
    if target is None:
        target = ps[-1]
    return wrap_deg(math.degrees(yaw_from_quat(target.pose.orientation) - h0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bagdir")
    ap.add_argument("--yaw-on", type=float, default=4.0,
                    help="실제회전 yaw-rate 임계(deg/s, EMA평활 후). bag 16:24: 회전 median 5, 직진 p90 2.1")
    ap.add_argument("--yaw-ema", type=float, default=0.1, help="yaw-rate EMA 계수(노드와 동기)")
    ap.add_argument("--arm", type=float, default=35.0, help="route 회전기대 임계(deg)")
    ap.add_argument("--lookahead", type=float, default=12.0, help="route 전방 순헤딩 윈도우(m)")
    ap.add_argument("--min-turn-s", type=float, default=0.4, help="실제회전 최소 지속(s)")
    args = ap.parse_args()

    B = load_bag(args.bagdir)
    def series(topic, fn):
        return [(t, fn(m)) for t, m in B.get(topic, [])]

    # raw yaw-rate를 노드와 동일하게 EMA 평활(raw는 스파이크라 지속 회전 미검출).
    raw_yaw = series("/imu/data", lambda m: math.degrees(m.angular_velocity.z))
    yaw_rate = []
    e = 0.0
    for t, v in raw_yaw:
        e = (1.0 - args.yaw_ema) * e + args.yaw_ema * v
        yaw_rate.append((t, e))
    speed = series("/wheel/odom", lambda m: m.twist.twist.linear.x)
    state = series("/route/turn_state", lambda m: m.data)
    route_dep = series("/localization/route_departure", lambda m: m.data)
    progress = series("/route_progress", lambda m: m.data)
    behavior = series("/behavior_state", lambda m: m.data)
    ego = series("/ego_pose", lambda m: (m.pose.position.x, m.pose.position.y))
    refpath = B.get("/reference_path", [])
    lm = series("/landmark/pass", lambda m: m.data)

    print("=" * 70)
    print("BAG:", os.path.basename(args.bagdir.rstrip("/")))
    print("토픽 유무:", {k: len(B.get(k, [])) for k in
          ["/route/turn_state", "/imu/data", "/wheel/odom", "/route_progress",
           "/reference_path", "/ego_pose", "/landmark/pass"]})
    if not yaw_rate or not state:
        sys.exit("필수 토픽(/imu/data 또는 /route/turn_state) 없음 — 녹화 확인.")
    t0 = yaw_rate[0][0]
    def rel(t): return t - t0

    # ---- 1) 실제 회전 이벤트 검출(yaw-rate) ----
    moving = lambda t: abs(at_time(speed, t) or 0.0) >= 0.05   # RC카 저속(회전중 평균 0.1m/s)
    yr_bool = [(t, abs(v) > args.yaw_on and moving(t)) for t, v in yaw_rate]
    raw = intervals(yr_bool)
    turns = [(s, e) for s, e in raw if e - s >= args.min_turn_s]
    print("\n[1] 실제 회전 이벤트(|yaw|>%.0f°/s, >%.1fs): %d개" % (args.yaw_on, args.min_turn_s, len(turns)))

    # ---- TURN_DR 구간(노드 분류) ----
    dr_bool = [(t, s == "TURN_DR") for t, s in state]
    dr_int = intervals(dr_bool)

    # ---- 2)+4)+5) 회전별 매칭/타이밍/드리프트/anchor ----
    matched_dr = set()
    print("\n[2/4/5] 회전별 — onset지연 / route기대 / 진입위치오차 / anchor후거리")
    for s, e in turns:
        # 그 회전과 겹치는 첫 TURN_DR
        dr = next(((ds, de) for k, (ds, de) in enumerate(dr_int)
                   if de >= s - 3.0 and ds <= e and matched_dr.add(k) is None), None)
        # 실제 onset(구간 내 첫 임계초과)
        onset = s
        ydir = "L" if (at_time(yaw_rate, (s + e) / 2) or 0) > 0 else "R"
        # 적분 회전각
        seg = [(t, v) for t, v in yaw_rate if s <= t <= e]
        ang = sum(v * (seg[i + 1][0] - seg[i][0]) for i, (t, v) in enumerate(seg[:-1]))
        rp = at_time([(t, m) for t, m in refpath], onset)
        route_ahead = route_turn_ahead_deg(rp, args.lookahead) if rp else float("nan")
        # 직전 정지선 accept 후 거리(station)
        s_onset = at_time(progress, onset)
        last_acc = None
        for t, typ in lm:
            if t <= onset and typ == "stopline":
                sp = at_time(progress, t)
                if sp is not None:
                    last_acc = sp
        dist_anchor = (abs(s_onset - last_acc) if (s_onset is not None and last_acc is not None)
                       else float("nan"))
        if dr:
            lag = dr[0] - onset
            p_dr = at_time(ego, dr[0]); p_on = at_time(ego, onset)
            poserr = (math.hypot(p_dr[0] - p_on[0], p_dr[1] - p_on[1])
                      if p_dr and p_on else float("nan"))
            # 진입 직전 DRIFT_WAIT 흡수 시간
            dw = [(t, st) for t, st in state if dr[0] - 5.0 <= t < dr[0]]
            dwell = sum(1 for _, st in dw if st == "DRIFT_WAIT") / max(1, len(dw))
            tag = "✓TURN_DR lag=%+.2fs 진입위치오차=%.2fm DRIFT_WAIT선행=%.0f%%" % (
                lag, poserr, 100 * dwell)
        else:
            tag = "✗미발동(FN) — 회전인데 TURN_DR 없음"
        print("  t=%5.1f~%5.1fs %s 적분%+.0f° | route기대=%+.0f°(arm %s) anchor후=%.1fm | %s" % (
            rel(s), rel(e), ydir, ang, route_ahead,
            "OK" if abs(route_ahead) > args.arm else "낮음", dist_anchor, tag))

    # 오발동(FP): 실제 회전과 안 겹치는 TURN_DR
    fp = 0
    for ds, de in dr_int:
        if not any(de >= s and ds <= e for s, e in turns):
            fp += 1
            print("  ⚠FP TURN_DR t=%5.1f~%5.1fs — 실제 회전과 무관" % (rel(ds), rel(de)))
    print("  → TP=%d FP=%d FN=%d" % (len(dr_int) - fp, fp,
                                     sum(1 for s, e in turns
                                         if not any(de >= s and ds <= e for ds, de in dr_int))))

    # ---- 3) yaw_rate 분리도 ----
    str_yr = [abs(v) for (t, v) in yaw_rate if at_time(state, t) == "STRAIGHT" and moving(t)]
    dr_yr = [abs(v) for (t, v) in yaw_rate if at_time(state, t) == "TURN_DR"]
    def pct(a, p): return sorted(a)[int(len(a) * p)] if a else float("nan")
    print("\n[3] yaw-rate 분리도(°/s): 직진 p99=%.1f median=%.1f | 회전 median=%.1f p10=%.1f" % (
        pct(str_yr, 0.99), statistics.median(str_yr) if str_yr else float("nan"),
        statistics.median(dr_yr) if dr_yr else float("nan"), pct(dr_yr, 0.10)))
    print("    임계 %.0f 적정성: 직진p99 < %.0f < 회전median 이어야 분리됨." % (args.yaw_on, args.yaw_on))

    # ---- 6) 셀 카운트 ----
    from collections import Counter
    cells = Counter(s for _, s in state)
    print("\n[6] turn_state 셀 분포(틱):", dict(cells))

    # ---- 7) route_departure 이벤트 ----
    dep_int = intervals(route_dep)
    print("\n[7] route_departure 이벤트: %d개" % len(dep_int))
    for ds, de in dep_int:
        beh = Counter(at_time(behavior, t) for t, _ in route_dep if ds <= t <= de)
        print("  t=%5.1f~%5.1fs behavior중=%s (NUDGE/OVERTAKE면 면제 실패 의심)" % (
            rel(ds), rel(de), dict(beh)))
    if not dep_int:
        print("  (없음 — 정상주행이면 기대)")
    print("=" * 70)


if __name__ == "__main__":
    main()
