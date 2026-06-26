#!/usr/bin/env python3
"""SIL before/after 영상: 같은방향 평행차로(A=y0, B=y3) + GPS가 B로 드리프트할 때 융합 ego가
어느 차로 중심선에 매핑되는지. route_constrain OFF(=구동작: 옆차로 B에 snap) vs ON(=현재 개선:
차로 A 유지). 폐루프 odom_to_ego(lane_correct)->pure_pursuit->sil_sim (test_M와 동일 시나리오).

출력: ~/valeo_kpi_logs/replay_video/beforeafter_SIL_parallel_lane.mp4
"""
import os, math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import imageio.v2 as imageio
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, Float32MultiArray
from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_system.odom_to_ego_node import OdomToEgoNode

OUT = "/home/jet2/valeo_kpi_logs/replay_video/beforeafter_SIL_parallel_lane.mp4"
STEPS = 1200
def qzw(y): return math.sin(y*0.5), math.cos(y*0.5)
def odom(x, y, yaw):
    o = Odometry(); o.pose.pose.position.x = float(x); o.pose.pose.position.y = float(y)
    z, w = qzw(yaw); o.pose.pose.orientation.z = z; o.pose.pose.orientation.w = w; return o
def ps(x, y, yaw=0.0):
    p = PoseStamped(); p.pose.position.x = float(x); p.pose.position.y = float(y)
    z, w = qzw(yaw); p.pose.orientation.z = z; p.pose.orientation.w = w; return p
def arr(d):
    m = Float32MultiArray(); m.data = [float(v) for v in d]; return m
def line(y, n=61, step=1.0): return [(i*step, y) for i in range(n)]

GPS = lambda i: min(2.6, 2.6 * i / 800.0)          # GPS 바이어스: 0->2.6m, 옆차로 B(3m)쪽
LANE_DEV = lambda ty: ty - 0.0                       # 카메라: 차로 A(y=0) 기준 횡위치


def run(route_constrain):
    cls = {"A": line(0.0), "B": line(3.0)}
    o2e = OdomToEgoNode()
    o2e._centerlines = cls
    o2e.route_constrain_enable = route_constrain
    o2e.lane_correct_enable = True
    o2e.lane_dev_sign = 1.0
    o2e.lane_heading_max_error_rad = math.pi/2
    o2e.lane_correct_max_m = 4.0
    o2e.lever_fwd = 0.0; o2e.lever_left = 0.0
    o2e.lane_dev_timeout_s = 0.5; o2e.lane_gap_hold_s = 2.0
    ctl = PurePursuitNode(); ctl.lane_follow_enable = False; ctl.heading_gain = 0.3
    sim = SilVehicleSim()
    bus = {"ego": None, "cmd": None}
    o2e.pub.publish = lambda m: bus.__setitem__("ego", m)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    for nm in ("error_pub", "status_pub", "debug_pub"):
        getattr(ctl, nm).publish = lambda m: None
    sim.ego_pub.publish = lambda m: None; sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None; sim.tf_broadcaster.sendTransform = lambda *a, **k: None
    ctl._on_path(Path(poses=[ps(x, y) for x, y in line(0.0)]))
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    rec = []  # (true_x, true_y, fused_x, fused_y, gps_x, gps_y)
    for i in range(STEPS):
        sim._step()
        o2e._on_lane_dev(Float32(data=float(LANE_DEV(sim.y))))
        o2e._on_odom(odom(sim.x, sim.y + GPS(i), sim.theta))
        ctl._on_ego(bus["ego"]); ctl._tick()
        if bus["cmd"] is not None: sim._on_cmd(arr(bus["cmd"]))
        e = bus["ego"].pose.position
        rec.append((sim.x, sim.y, e.x, e.y, sim.x, sim.y + GPS(i)))
    o2e.destroy_node(); ctl.destroy_node(); sim.destroy_node()
    return np.array(rec)


def main():
    rclpy.init()
    off = run(False)   # 구동작
    on = run(True)     # 현재 개선
    rclpy.shutdown()

    fig, axs = plt.subplots(2, 1, figsize=(13, 8), dpi=100, sharex=True)
    panels = [(axs[0], off, 'BEFORE (route_constrain OFF): 융합 ego가 옆차로 B로 snap', '#d00'),
              (axs[1], on,  'AFTER (route_constrain ON): 차로 A 유지', '#0a0')]
    arts = []
    for ax, data, ttl, col in panels:
        ax.axhline(0.0, color='#888', lw=8, alpha=.25)
        ax.axhline(3.0, color='#888', lw=8, alpha=.25)
        ax.text(1, 0.6, 'lane A (route)', color='#555'); ax.text(1, 3.6, 'lane B (인접 같은방향)', color='#555')
        gt, = ax.plot([], [], '.', color='#06f', ms=3, alpha=.5, label='GPS raw')
        ft, = ax.plot([], [], '-', color=col, lw=2, label='융합 ego(매핑)')
        tt, = ax.plot([], [], '-', color='#000', lw=1, alpha=.6, label='실제 차량')
        fd, = ax.plot([], [], 'o', color=col, ms=11)
        td, = ax.plot([], [], 's', color='#000', ms=6)
        ax.set_xlim(0, 62); ax.set_ylim(-2.5, 5.5); ax.set_title(ttl, fontsize=12)
        ax.legend(loc='lower right', fontsize=9); ax.grid(alpha=.15); ax.set_ylabel('y (m)')
        arts.append((gt, ft, tt, fd, td))
    axs[1].set_xlabel('x (m)')
    sup = fig.suptitle('', fontsize=13)

    FPS = 20; STR = 4
    N = STEPS // STR
    frames = []
    for k in range(N):
        j = k * STR
        for (gt, ft, tt, fd, td), data in ((arts[0], off), (arts[1], on)):
            gt.set_data(data[:j+1, 4], data[:j+1, 5])
            ft.set_data(data[:j+1, 2], data[:j+1, 3])
            tt.set_data(data[:j+1, 0], data[:j+1, 1])
            fd.set_data([data[j, 2]], [data[j, 3]])
            td.set_data([data[j, 0]], [data[j, 1]])
        sup.set_text('평행차로 오매핑 SIL  step=%d/%d  GPS 바이어스=%.2fm (옆차로 B쪽)  |  '
                     'BEFORE ego_y=%.2f  AFTER ego_y=%.2f' % (j, STEPS, GPS(j), off[j, 3], on[j, 3]))
        fig.canvas.draw()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8)
        w, h = fig.canvas.get_width_height(); frames.append(buf.reshape(h, w, 3).copy())
    imageio.mimsave(OUT, frames, fps=FPS, codec='libx264', quality=7)
    print("WROTE", OUT, len(frames), "frames")
    print("최종 ego_y  BEFORE=%.2f (B≈3이면 옆차로 매핑)  AFTER=%.2f (A≈0이면 차로 유지)"
          % (off[-1, 3], on[-1, 3]))
    print("실차량 최대 |y|  BEFORE=%.2f  AFTER=%.2f" % (np.abs(off[:, 1]).max(), np.abs(on[:, 1]).max()))


if __name__ == "__main__":
    main()
