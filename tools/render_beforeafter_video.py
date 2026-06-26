#!/usr/bin/env python3
"""before/after 나란히 영상: 기록 ego(무패치) vs 패치 노드(현재 개선 전체) 재생.

before = bag의 /ego_pose(구 배포 노드 출력). after = 패치 odom_to_ego를 인프로세스로 재생
(slew + jump_gate clamp + sticky/route_constrain + 조건기반 재획득). HD맵·GPS 위에 오버레이.

사용:  python3 tools/render_beforeafter_video.py <bag_dir> [speed] [out.mp4]
"""
import sys, os, math, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import imageio.v2 as imageio
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from valeo_system.odom_to_ego_node import OdomToEgoNode

BAG = sys.argv[1]
SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 14.0
OUT = sys.argv[3] if len(sys.argv) > 3 else (
    "/home/jet2/valeo_kpi_logs/replay_video/beforeafter_%s.mp4" % BAG.rstrip('/').split('_')[-1])
MAP = os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")
TOPO = os.path.expanduser("~/ros2_ws/maps/route_topology_2023.json")
OFF = (-657.7544, -188.8528)
FPS = 15


class FakeClock:
    def __init__(self): self.ns = 0
    def now(self): return Time(nanoseconds=int(self.ns))


def read_bag():
    r = SequentialReader(); r.open(StorageOptions(uri=BAG, storage_id='sqlite3'), ConverterOptions('', ''))
    want = {'/odometry/global': Odometry, '/wheel/odom': Odometry,
            '/lane/center_deviation': Float32, '/odometry/gps': Odometry, '/ego_pose': PoseStamped}
    msgs = []
    while r.has_next():
        tp, raw, t = r.read_next()
        if tp in want:
            msgs.append((t, tp, deserialize_message(raw, want[tp])))
    msgs.sort(key=lambda m: m[0])
    return msgs


def replay_after(msgs):
    node = OdomToEgoNode()
    node.set_parameters([Parameter('map_path', Parameter.Type.STRING, MAP),
                         Parameter('map_offset_xy', Parameter.Type.DOUBLE_ARRAY, list(OFF)),
                         Parameter('topology_path', Parameter.Type.STRING, TOPO)])
    node._load_centerlines(); node._link_neighbors = {}; node._load_topology()
    node.lane_correct_enable = True; node.jump_gate_enable = True; node.route_constrain_enable = False
    clk = FakeClock(); node.get_clock = lambda: clk
    out = []; cap = {'t': 0.0}
    node.pub.publish = lambda m: out.append((cap['t'], m.pose.position.x, m.pose.position.y))
    for t, tp, m in msgs:
        clk.ns = t; cap['t'] = t * 1e-9
        if tp == '/wheel/odom': node._on_wheel_odom(m)
        elif tp == '/lane/center_deviation': node._on_lane_dev(m)
        elif tp == '/odometry/global': node._on_odom(m)
    node.destroy_node()
    return np.array(out)


def main():
    rclpy.init()
    msgs = read_bag()
    before = np.array([[t*1e-9, m.pose.position.x, m.pose.position.y]
                       for t, tp, m in msgs if tp == '/ego_pose'])
    gps = np.array([[t*1e-9, m.pose.pose.position.x, m.pose.pose.position.y]
                    for t, tp, m in msgs if tp == '/odometry/gps'])
    after = replay_after(msgs)
    rclpy.shutdown()
    t0 = min(before[0, 0], after[0, 0], gps[0, 0])
    for a in (before, after, gps): a[:, 0] -= t0
    T = max(before[-1, 0], after[-1, 0])

    # 뷰: after-ego + GPS 1~99 퍼센타일(극단 GPS 이상치 제외)
    allx = np.concatenate([after[:, 1], np.percentile(gps[:, 1], [1, 99]), np.percentile(before[:, 1], [2, 98])])
    ally = np.concatenate([after[:, 2], np.percentile(gps[:, 2], [1, 99]), np.percentile(before[:, 2], [2, 98])])
    pad = 12
    xmin, xmax = allx.min()-pad, allx.max()+pad
    ymin, ymax = ally.min()-pad, ally.max()+pad

    def cxy(f):
        c = f['coords']; c = [c] if isinstance(c, dict) else c
        return [(p['x']+OFF[0], p['y']+OFF[1]) for p in c]
    # 맵 라인(전 레이어, 주행구역 근처)
    maplines = []
    for f in load_json_features():
        xy = cxy(f)
        if f['type'] in ('line', 'polygon') and any(xmin <= x <= xmax and ymin <= y <= ymax for x, y in xy):
            maplines.append(xy)

    fig, axs = plt.subplots(1, 2, figsize=(20, 10), dpi=100, sharex=True, sharey=True)
    arts = []
    for ax, ttl, col in ((axs[0], 'BEFORE (무패치 기록 ego)', '#d00'),
                         (axs[1], 'AFTER (현재 개선: gate+sticky+조건재획득+slew)', '#0a0')):
        for xy in maplines:
            ax.plot([p[0] for p in xy], [p[1] for p in xy], '-', color='#bbb', lw=0.8, alpha=.6, zorder=1)
        gt, = ax.plot([], [], '.', color='#06f', ms=2, alpha=.45, zorder=2, label='GPS raw')
        et, = ax.plot([], [], '-', color=col, lw=1.6, zorder=3, label='ego')
        ed, = ax.plot([], [], 'o', color=col, ms=9, zorder=4)
        gd, = ax.plot([], [], 'o', color='#06f', ms=6, mfc='none', zorder=4)
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax); ax.set_aspect('equal')
        ax.set_title(ttl, fontsize=13); ax.grid(alpha=.15); ax.legend(loc='upper right', fontsize=10)
        arts.append((gt, et, ed, gd))
    sup = fig.suptitle('', fontsize=14)

    N = int(T / SPEED * FPS)
    def upto(a, tt):
        i = np.searchsorted(a[:, 0], tt); return a[:i]
    frames = []
    for k in range(N):
        tt = k / FPS * SPEED
        b = upto(before, tt); a = upto(after, tt); g = upto(gps, tt)
        for (gt, et, ed, gd), e in ((arts[0], b), (arts[1], a)):
            et.set_data(e[:, 1], e[:, 2]); gt.set_data(g[:, 1], g[:, 2])
            if len(e): ed.set_data([e[-1, 1]], [e[-1, 2]])
            if len(g): gd.set_data([g[-1, 1]], [g[-1, 2]])
        bj = np.hypot(np.diff(b[:, 1]), np.diff(b[:, 2])).max()*100 if len(b) > 1 else 0
        aj = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])).max()*100 if len(a) > 1 else 0
        sup.set_text('%s  t=%5.1fs  누적 최대 per-step 점프  BEFORE=%.0fcm  AFTER=%.0fcm'
                     % (os.path.basename(BAG), tt, bj, aj))
        fig.canvas.draw()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8)
        w, h = fig.canvas.get_width_height(); frames.append(buf.reshape(h, w, 3).copy())
        if k % 50 == 0: print("  frame %d/%d" % (k, N))
    imageio.mimsave(OUT, frames, fps=FPS, codec='libx264', quality=7)
    print("WROTE", OUT, len(frames), "frames")


_FEAT = None
def load_json_features():
    global _FEAT
    if _FEAT is None:
        _FEAT = json.load(open(MAP))['features']
    return _FEAT


if __name__ == "__main__":
    main()
