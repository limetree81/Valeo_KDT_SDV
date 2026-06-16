#!/usr/bin/env python3
# [1-1] LiDAR /scan 검증 — /scan 없으면 RPLIDAR C1 launch를 자동 실행한다.
#   합격: /scan 존재, 발행주기 >=5Hz(공칭 10Hz), 거리값이 [0.05,12]m 안에 있음.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-1", "LiDAR /scan 검증")
T.require_ros()
from sensor_msgs.msg import LaserScan

with T.RosTester("t_1_1_lidar") as r:
    r.ensure_topic(
        "/scan",
        ["ros2", "launch", "sllidar_ros2", "sllidar_c1_launch.py"],
        timeout_s=30.0,
        label="sllidar_ros2 sllidar_c1_launch.py",
        hint="1) LiDAR USB 전원/포트/권한 확인\n2) launch의 serial_port 설정 확인\n3) 수동 확인: ros2 topic hz /scan",
    )
    timed = r.wait_for_messages(
        "/scan",
        LaserScan,
        min_count=20,
        timeout_s=25.0,
        label="/scan",
        hint="LiDAR 모터가 도는지 확인하고, ros2 topic hz /scan 으로 실제 주기를 확인",
    )
    msgs = [m for _, m in timed]
    rate = r.observed_rate(timed)
    T.info("수신 %d개, 관측 주기 %.1f Hz" % (len(msgs), rate))
    if rate < 5.0:
        T.failed(
            "VAL_RATE",
            "발행 주기 %.1f Hz < 5 Hz" % rate,
            "1) LiDAR 전원/USB 케이블/전압 강하 확인\n2) 다른 프로세스가 serial_port를 잡고 있는지 확인\n3) ros2 topic hz /scan 으로 수동 재측정",
        )
    # 유효 거리값 범위 점검
    valid = [d for m in msgs for d in m.ranges
             if d == d and d not in (float("inf"),) and m.range_min <= d <= m.range_max]
    if not valid:
        T.failed("VAL_RANGE", "유효 거리값이 하나도 없음 (전면 차폐/센서 이상)")
    lo, hi = min(valid), max(valid)
    T.info("거리값 범위 %.2f~%.2f m (유효 %d점)" % (lo, hi, len(valid)))
    T.passed("/scan %.1fHz, 유효 거리값 %d점" % (rate, len(valid)))
