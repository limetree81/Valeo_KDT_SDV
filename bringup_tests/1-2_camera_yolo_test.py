#!/usr/bin/env python3
# [1-2] 카메라 + YOLO 검증 — 필요하면 camera_node/yolo26_detector를 자동 실행한다.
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
    r.ensure_topic(
        "/image_raw",
        ["ros2", "run", "yolo_tracking", "camera_node"],
        timeout_s=20.0,
        label="yolo_tracking camera_node",
        hint="1) 카메라 장치(/dev/video*) 연결/권한 확인\n2) 다른 프로세스가 카메라를 점유했는지 확인\n3) 수동 확인: ros2 topic hz /image_raw",
    )
    timed_imgs = r.wait_for_messages(
        "/image_raw",
        Image,
        min_count=5,
        timeout_s=20.0,
        label="/image_raw",
        hint="카메라 장치/권한과 camera_node 로그를 확인",
    )
    imgs = [m for _, m in timed_imgs]
    T.info("/image_raw %d프레임 (%dx%d)" % (len(imgs), imgs[0].width, imgs[0].height))

    r.ensure_topic(
        "/detections",
        ["ros2", "run", "yolo_tracking", "yolo26_detector"],
        timeout_s=45.0,
        label="yolo_tracking yolo26_detector",
        hint="1) YOLO .engine 경로 확인\n2) TensorRT/CUDA 로드 로그 확인\n3) /image_raw가 계속 들어오는지 확인",
    )
    timed_dets = r.wait_for_messages(
        "/detections",
        Float32MultiArray,
        min_count=3,
        timeout_s=45.0,
        label="/detections",
        hint="YOLO 모델 로드, TensorRT/CUDA, /image_raw 입력을 순서대로 확인",
    )
    dets = [m for _, m in timed_dets]
    last = dets[-1].data
    lat = last[5] if len(last) > 5 else None
    T.info("/detections %d회, 마지막 추론지연=%s ms" % (len(dets), ("%.1f" % lat) if lat else "N/A"))
    if lat is None:
        T.failed("VAL_RANGE", "/detections 레이아웃이 기대와 다름(data[5]=지연 없음)")
    T.passed("카메라·YOLO 파이프라인 동작 (지연 %.1f ms)" % lat)
