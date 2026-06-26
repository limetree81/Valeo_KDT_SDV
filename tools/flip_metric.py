#!/usr/bin/env python3
"""차로 멤버십 플립(=평행 옆차로 오매핑/사각형) 지표 — 기록 ego(전) vs 패치 파이프라인(후).

각 ego 샘플에서 heading gate(±90°)를 통과하는 가장 가까운 중심선 id를 구하고, 연속 샘플에서
id가 '종방향 이웃이 아닌' 링크로 바뀌면 lateral flip(평행차로 전환)으로 센다. A->B 후 짧은
창 안에 B->A로 돌아오면 oscillation(왕복=사각형)으로 센다.

사용:  python3 tools/flip_metric.py <bag_dir>
"""
import sys, os, math, json
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from hd_planning import path_geometry as geom
from hd_planning.hd_map_io import load_hd_map
from valeo_system.odom_to_ego_node import OdomToEgoNode

BAG = sys.argv[1]
MAP = os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")
TOPO = os.path.expanduser("~/ros2_ws/maps/route_topology_2023.json")
OFF = (-657.7544, -188.8528)
MAX_DIST = 5.0      # 이보다 멀면 '차로 없음'(None)
OSC_WIN_S = 1.5     # 왕복 판정 시간창


def yaw_q(o): return math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))
def wrap(a):
    while a > math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a


class FakeClock:
    def __init__(self): self.ns = 0
    def now(self): return Time(nanoseconds=int(self.ns))


def read_bag():
    r = SequentialReader(); r.open(StorageOptions(uri=BAG, storage_id='sqlite3'), ConverterOptions('', ''))
    want = {'/odometry/global': Odometry, '/wheel/odom': Odometry,
            '/lane/center_deviation': Float32, '/ego_pose': PoseStamped}
    msgs = []
    while r.has_next():
        tp, raw, t = r.read_next()
        if tp in want:
            msgs.append((t, tp, deserialize_message(raw, want[tp])))
    msgs.sort(key=lambda m: m[0])
    return msgs


def recorded_ego(msgs):
    return [(t*1e-9, m.pose.position.x, m.pose.position.y, yaw_q(m.pose.orientation))
            for t, tp, m in msgs if tp == '/ego_pose']


def replay_after(msgs):
    node = OdomToEgoNode()
    node.set_parameters([Parameter('map_path', Parameter.Type.STRING, MAP),
                         Parameter('map_offset_xy', Parameter.Type.DOUBLE_ARRAY, list(OFF)),
                         Parameter('topology_path', Parameter.Type.STRING, TOPO)])
    node._load_centerlines(); node._link_neighbors = {}; node._load_topology()
    node.lane_correct_enable = True; node.jump_gate_enable = True; node.route_constrain_enable = True
    clk = FakeClock(); node.get_clock = lambda: clk
    out = []; cap = {'t': 0, 'yaw': 0.0}
    node.pub.publish = lambda m: out.append((cap['t'], m.pose.position.x, m.pose.position.y, cap['yaw']))
    for t, tp, m in msgs:
        clk.ns = t; cap['t'] = t*1e-9
        if tp == '/wheel/odom': node._on_wheel_odom(m)
        elif tp == '/lane/center_deviation': node._on_lane_dev(m)
        elif tp == '/odometry/global':
            cap['yaw'] = yaw_q(m.pose.pose.orientation); node._on_odom(m)
    node.destroy_node()
    return out


def load_map_near(ego):
    hd = load_hd_map(MAP); lay = hd.get('layers', {})
    cls = {cid: geom.apply_offset(pts, OFF[0], OFF[1]) for cid, pts in hd['centerlines'].items()
           if lay.get(cid) == 'SEC01_2023_a2_link'}
    xs = [e[1] for e in ego]; ys = [e[2] for e in ego]
    x0, x1, y0, y1 = min(xs)-15, max(xs)+15, min(ys)-15, max(ys)+15
    near = {cid: pts for cid, pts in cls.items()
            if any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in pts)}
    topo = json.load(open(TOPO))['topology']
    n2l = {}
    for lid, ft in topo.items():
        if ft and len(ft) >= 2:
            for n in (ft[0], ft[1]): n2l.setdefault(n, set()).add(lid)
    nb = {}
    for lid, ft in topo.items():
        if ft and len(ft) >= 2:
            nb[lid] = (n2l.get(ft[0], set()) | n2l.get(ft[1], set())) - {lid}
    return near, nb


def nearest_id(near, x, y, yaw):
    best, bd = None, MAX_DIST
    for cid, pts in near.items():
        if len(pts) < 2: continue
        pr = geom.project_point(pts, x, y)
        seg = max(0, min(int(pr["seg"]), len(pts)-2))
        h = math.atan2(pts[seg+1][1]-pts[seg][1], pts[seg+1][0]-pts[seg][0])
        if abs(wrap(yaw - h)) > math.pi/2: continue
        if pr["dist"] < bd: bd = pr["dist"]; best = cid
    return best


def flips(ego, near, nb):
    ids = [nearest_id(near, x, y, yw) for _, x, y, yw in ego]
    ts = [e[0] for e in ego]
    lateral = 0; changes = 0; osc = 0
    last_lat = None  # (from, to, time)
    for i in range(1, len(ids)):
        a, b = ids[i-1], ids[i]
        if a is None or b is None or a == b: continue
        changes += 1
        longitudinal = (b in nb.get(a, set())) or (a in nb.get(b, set()))
        if longitudinal: continue
        lateral += 1
        if last_lat and last_lat[1] == a and last_lat[0] == b and (ts[i]-last_lat[2]) <= OSC_WIN_S:
            osc += 1
        last_lat = (a, b, ts[i])
    valid = sum(1 for x in ids if x is not None)
    return dict(n=len(ids), valid=valid, changes=changes, lateral=lateral, osc=osc)


def main():
    rclpy.init()
    msgs = read_bag()
    before = recorded_ego(msgs)
    after = replay_after(msgs)
    near, nb = load_map_near(before + after)
    print("bag: %s  (근처 a2_link=%d)" % (BAG, len(near)))
    mb = flips(before, near, nb); ma = flips(after, near, nb)
    print("\n%-30s %12s %12s" % ("플립 지표", "기록(전)", "패치(후)"))
    print("-" * 56)
    print("%-30s %12d %12d" % ("ego 샘플 수", mb['n'], ma['n']))
    print("%-30s %12d %12d" % ("차로내 샘플(gate통과)", mb['valid'], ma['valid']))
    print("%-30s %12d %12d" % ("최근접 링크 변경(전체)", mb['changes'], ma['changes']))
    print("%-30s %12d %12d" % ("lateral flip(평행차로 전환)", mb['lateral'], ma['lateral']))
    print("%-30s %12d %12d" % ("oscillation 왕복(사각형)", mb['osc'], ma['osc']))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
