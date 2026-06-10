#!/usr/bin/env python3
# [1-2] 카메라 + YOLO 검증 — /image_raw 와 /detections 가 흐르는지.
#   합격: /image_raw 프레임 수신, /detections 수신, 추론지연(detections[5]) 출력.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-2", "카메라 + YOLO26 검증")
T.require_ros()
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

with T.RosTester("t_1_2_cam") as r:
    if not r.has_topic("/image_raw"):
        T.failed("ROS_NO_TOPIC", "/image_raw 없음 — camera_node 미기동/카메라 미연결",
                 "ros2 run yolo_tracking camera_node")
    imgs = r.collect("/image_raw", Image, seconds=2.0)
    if not imgs:
        T.failed("ROS_NO_MSG", "/image_raw 프레임 없음 (카메라 장치/권한 확인: /dev/video*)")
    T.info("/image_raw %d프레임 (%dx%d)" % (len(imgs), imgs[0].width, imgs[0].height))

    if not r.has_topic("/detections"):
        T.failed("ROS_NO_TOPIC", "/detections 없음 — yolo26_detector 미기동/.engine 미로드",
                 "ros2 run yolo_tracking yolo26_detector")
    dets = r.collect("/detections", Float32MultiArray, seconds=3.0)
    if not dets:
        T.failed("ROS_NO_MSG", "/detections 없음 (YOLO 추론 미동작 — 모델/TensorRT 확인)")
    last = dets[-1].data
    lat = last[5] if len(last) > 5 else None
    T.info("/detections %d회, 마지막 추론지연=%s ms" % (len(dets), ("%.1f" % lat) if lat else "N/A"))
    if lat is None:
        T.failed("VAL_RANGE", "/detections 레이아웃이 기대와 다름(data[5]=지연 없음)")
    T.passed("카메라·YOLO 파이프라인 동작 (지연 %.1f ms)" % lat)
