#!/usr/bin/env python3
# [3-1] 위치추정 검증 — 이중 EKF 출력과 /ego_pose 브리지.
#   합격: /odometry/filtered(로컬), /odometry/global(전역) 갱신, /ego_pose 발행.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("3-1", "이중 EKF + /ego_pose")
T.require_ros()
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

with T.RosTester("t_3_1_loc") as r:
    if not r.has_topic("/odometry/filtered"):
        T.failed("ROS_NO_TOPIC", "/odometry/filtered 없음 — 로컬 EKF(ekf_filter_node) 미기동",
                 "EKF는 /wheel/odom·/imu/data 입력이 필요(1-3 먼저 통과)")
    loc = r.collect("/odometry/filtered", Odometry, seconds=3.0)
    if not loc:
        T.failed("ROS_NO_MSG", "로컬 EKF 출력 갱신 없음 (입력 odom/imu 확인)")
    T.info("/odometry/filtered %d회" % len(loc))

    if not r.has_topic("/odometry/global"):
        T.info("주의: /odometry/global 없음 — ekf_mode=local_only 거나 전역 EKF 미기동")
    else:
        T.info("/odometry/global 존재(전역 EKF+GPS)")

    if not r.has_topic("/ego_pose"):
        T.failed("WIRING_GAP", "/ego_pose 없음 — odom_to_ego_node 미기동 → 계획/제어 루프 안 닫힘",
                 "ros2 run valeo_system odom_to_ego_node")
    ego = r.collect("/ego_pose", PoseStamped, seconds=2.0)
    if not ego:
        T.failed("ROS_NO_MSG", "/ego_pose 갱신 없음 (브리지 입력 토픽 ego_pose_source 확인)")
    T.passed("로컬 EKF·/ego_pose 동작 (전역 EKF/프레임 정합은 3-2에서)")
