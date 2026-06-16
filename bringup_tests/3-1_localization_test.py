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
        T.failed(
            "ROS_NO_TOPIC",
            "/odometry/filtered 없음 — 로컬 EKF 출력 토픽을 찾지 못함",
            "1) 1-3 CAN odom/IMU가 PASS인지 먼저 확인\n"
            "2) 위치추정 포함 launch를 실행: ros2 launch valeo_odom_bridge full_bringup.launch.py\n"
            "3) 확인: ros2 topic list | grep odometry",
        )
    loc = r.wait_for_messages(
        "/odometry/filtered",
        Odometry,
        min_count=3,
        timeout_s=15.0,
        label="/odometry/filtered",
        hint="/wheel/odom, /imu/data 입력과 EKF 로그를 확인",
    )
    T.info("/odometry/filtered %d회" % len(loc))

    if not r.has_topic("/odometry/global"):
        T.info("주의: /odometry/global 없음 — ekf_mode=local_only 이거나 GPS/EKF 전역 출력 조건이 아직 안 맞음")
    else:
        T.info("/odometry/global 존재(전역 EKF+GPS)")

    if not r.has_topic("/ego_pose"):
        T.failed(
            "WIRING_GAP",
            "/ego_pose 없음 — 계획/제어가 받을 PoseStamped 브리지 출력이 없음",
            "1) system.launch를 쓰거나 odom_to_ego_node를 실행\n"
            "2) ego_pose_source 파라미터가 실제 Odometry 토픽과 맞는지 확인",
        )
    ego = r.wait_for_messages(
        "/ego_pose",
        PoseStamped,
        min_count=2,
        timeout_s=10.0,
        label="/ego_pose",
        hint="odom_to_ego_node 입력 토픽과 ego_pose_source 설정 확인",
    )
    T.passed("로컬 EKF·/ego_pose 동작 (전역 EKF/프레임 정합은 3-2에서)")
