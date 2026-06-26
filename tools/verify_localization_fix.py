#!/usr/bin/env python3
"""ego_pose 안정화(점프 게이트 + sticky 링크 선택) 검증 — 같은 bag, 수정 전/후 비교.

실제 패치된 odom_to_ego_node를 인프로세스로 구동하여 bag의 입력 토픽
(/odometry/global, /wheel/odom, /lane/center_deviation)을 헤더시각 순서대로 먹이고,
발행된 /ego_pose를 캡처한다. flags OFF(jump_gate/route_constrain 끔)=수정 전,
ON=수정 후. 지표: (1) ego per-step 점프(cm) 분포, (2) ego-GPS 거리, (3) >30cm 점프 횟수.

사용:  python3 tools/verify_localization_fix.py <bag_dir> [map_json] [topology_json]
"""
import sys, os, math
import numpy as np

import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from valeo_system.odom_to_ego_node import OdomToEgoNode

BAG = sys.argv[1]
MAP = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else "~/ros2_ws/maps/testarea_all_enu.json")
TOPO = os.path.expanduser(sys.argv[3] if len(sys.argv) > 3 else "~/ros2_ws/maps/route_topology_2023.json")
MAP_OFFSET = [-657.7544, -188.8528]   # 배포 common.yaml map_offset_xy


class FakeClock:
    def __init__(self): self.ns = 0
    def now(self): return Time(nanoseconds=int(self.ns))


def read_bag():
    r = SequentialReader()
    r.open(StorageOptions(uri=BAG, storage_id='sqlite3'), ConverterOptions('', ''))
    want = {'/odometry/global': Odometry, '/wheel/odom': Odometry,
            '/lane/center_deviation': Float32, '/odometry/gps': Odometry}
    msgs = []
    while r.has_next():
        tp, raw, t = r.read_next()
        if tp in want:
            msgs.append((t, tp, deserialize_message(raw, want[tp])))
    msgs.sort(key=lambda m: m[0])
    return msgs


def run_pass(msgs, jump_gate, route_constrain, lane_correct=True):
    node = OdomToEgoNode()
    node.set_parameters([
        Parameter('map_path', Parameter.Type.STRING, MAP),
        Parameter('map_offset_xy', Parameter.Type.DOUBLE_ARRAY, MAP_OFFSET),
        Parameter('topology_path', Parameter.Type.STRING, TOPO),
    ])
    if lane_correct:
        node._load_centerlines()
        node._link_neighbors = {}
        node._load_topology()
    node.lane_correct_enable = lane_correct
    node.jump_gate_enable = jump_gate
    node.route_constrain_enable = route_constrain
    clk = FakeClock()
    node.get_clock = lambda: clk
    cap = {'t': 0}
    out = []
    node.pub.publish = lambda m: out.append((cap['t'], m.pose.position.x, m.pose.position.y))
    for t, tp, m in msgs:
        clk.ns = t
        cap['t'] = t
        if tp == '/wheel/odom':
            node._on_wheel_odom(m)
        elif tp == '/lane/center_deviation':
            node._on_lane_dev(m)
        elif tp == '/odometry/global':
            node._on_odom(m)
    node.destroy_node()
    return np.array(out, dtype=float)


def metrics(ego, gps):
    d = np.hypot(np.diff(ego[:, 1]), np.diff(ego[:, 2])) if len(ego) > 1 else np.array([0.0])
    # ego-GPS distance (ego 시각마다 가장 가까운 gps)
    if len(gps):
        gt = gps[:, 0]
        idx = np.searchsorted(gt, ego[:, 0]).clip(1, len(gt) - 1)
        gx = gps[idx, 1]; gy = gps[idx, 2]
        gap = np.hypot(ego[:, 1] - gx, ego[:, 2] - gy)
    else:
        gap = np.array([float('nan')])
    return dict(maxjump=d.max() * 100, j30=int((d > 0.3).sum()), j100=int((d > 1.0).sum()),
                path=d.sum(), gap_mean=float(np.nanmean(gap)), gap_max=float(np.nanmax(gap)))


def main():
    rclpy.init()
    msgs = read_bag()
    gps = np.array([[t, m.pose.pose.position.x, m.pose.pose.position.y]
                    for t, tp, m in msgs if tp == '/odometry/gps'], dtype=float)
    n_glob = sum(1 for _, tp, _ in msgs if tp == '/odometry/global')
    n_lane = sum(1 for _, tp, _ in msgs if tp == '/lane/center_deviation')
    print("bag: %s" % BAG)
    print("  /odometry/global=%d  /lane/center_deviation=%d  /odometry/gps=%d"
          % (n_glob, n_lane, len(gps)))
    gate_only = "--gate-only" in sys.argv
    if gate_only:
        # failure A(입력 GPS 텔레포트=게이트)만 격리: lane_correct off로 중심선 스캔 없이 빠르게.
        print("  [--gate-only] lane_correct off, jump_gate OFF vs ON 비교")
        before = run_pass(msgs, jump_gate=False, route_constrain=False, lane_correct=False)
        after = run_pass(msgs, jump_gate=True, route_constrain=False, lane_correct=False)
    else:
        before = run_pass(msgs, jump_gate=False, route_constrain=False)
        after = run_pass(msgs, jump_gate=True, route_constrain=True)
    mb = metrics(before, gps); ma = metrics(after, gps)
    print("\n%-22s %12s %12s" % ("지표", "수정전(OFF)", "수정후(ON)"))
    print("-" * 48)
    print("%-22s %12.0f %12.0f" % ("최대 per-step 점프(cm)", mb['maxjump'], ma['maxjump']))
    print("%-22s %12d %12d" % (">100cm 점프 횟수", mb['j100'], ma['j100']))
    print("%-22s %12d %12d" % (">30cm 점프 횟수", mb['j30'], ma['j30']))
    print("%-22s %12.2f %12.2f" % ("ego-GPS 거리 평균(m)", mb['gap_mean'], ma['gap_mean']))
    print("%-22s %12.2f %12.2f" % ("ego-GPS 거리 최대(m)", mb['gap_max'], ma['gap_max']))
    print("%-22s %12.1f %12.1f" % ("ego 누적경로(m)", mb['path'], ma['path']))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
