#!/usr/bin/env python3
# valeo_system — RT-MonoDepth-S(ms, metric) 라이브 종방향 거리 노드 (필드 테스트용).
"""depth_prior_node: 정면 카메라(/image_raw)에서 RT-MonoDepth-S(ms 메트릭)로 깊이를 추정해
전방 도로 ROI의 메트릭 거리를 발행한다(/perception/depth_forward_m). 기존 stopline CV(LAB→Canny→
Hough→LK flow)의 거리추정을 대체하는 실험 — mono+stereo 학습이라 스케일이 박혀 있어(KITTI 5.4)
optical flow·차속스케일 복원 없이 단일 프레임으로 거리가 나온다.

★안전: 기본은 모니터 전용(station_prior_enable=False) — 제어/측위 루프에 안 들어간다. 필드에서
거리 거동·GPU·스케일을 본 뒤에만 station_prior_enable로 hd_path 랜드마크 prior에 연결한다.
depth_scale는 KITTI 카메라 기준(5.4)이므로 우리 카메라에 맞춰 필드에서 보정해야 한다(파라미터).
"""
import os
import time
import math

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry


def disp_to_depth(disp, min_depth, max_depth):
    """monodepth2: sigmoid disparity -> depth (상대). stereo metric은 depth_scale로 곱."""
    min_disp = 1.0 / max_depth
    max_disp = 1.0 / min_depth
    scaled = min_disp + (max_disp - min_disp) * disp
    return 1.0 / scaled


class DepthPriorNode(Node):
    def __init__(self):
        super().__init__("depth_prior_node")
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter(
            "onnx_path", "~/ros2_ws/RT-MonoDepth/rtmono_ms_640x192.onnx")
        self.declare_parameter("net_width", 640)
        self.declare_parameter("net_height", 192)
        self.declare_parameter("process_rate_hz", 5.0)     # GPU 절약(YOLO 동시). 필드 튜닝.
        self.declare_parameter("min_depth", 0.1)
        self.declare_parameter("max_depth", 100.0)
        # ms 스테레오 메트릭 스케일. KITTI=5.4. ★우리 카메라에 맞춰 필드 보정.
        self.declare_parameter("depth_scale", 5.4)
        # 전방 도로 ROI(이미지 프레임 비율): 메트릭 거리 = 이 영역 깊이 중앙값.
        self.declare_parameter("roi_top_frac", 0.55)
        self.declare_parameter("roi_bot_frac", 0.85)
        self.declare_parameter("roi_xlo_frac", 0.40)
        self.declare_parameter("roi_xhi_frac", 0.60)
        self.declare_parameter("forward_topic", "/perception/depth_forward_m")
        # ★기본 OFF: 모니터 전용. True면 hd_path 랜드마크 prior로 연결.
        self.declare_parameter("station_prior_enable", False)
        self.declare_parameter("prior_topic", "/landmark/station_prior")
        self.declare_parameter("model_mode_topic", "/model_mode")
        self.declare_parameter("skip_on_lidar_only", True)  # GPU 과부하(lidar_only)면 건너뜀

        self.W = int(self.get_parameter("net_width").value)
        self.H = int(self.get_parameter("net_height").value)
        self.min_depth = float(self.get_parameter("min_depth").value)
        self.max_depth = float(self.get_parameter("max_depth").value)
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        self.roi = (float(self.get_parameter("roi_top_frac").value),
                    float(self.get_parameter("roi_bot_frac").value),
                    float(self.get_parameter("roi_xlo_frac").value),
                    float(self.get_parameter("roi_xhi_frac").value))
        self.station_prior_enable = bool(self.get_parameter("station_prior_enable").value)
        self.skip_on_lidar_only = bool(self.get_parameter("skip_on_lidar_only").value)

        onnx_path = os.path.expanduser(str(self.get_parameter("onnx_path").value))
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = 2
        self.sess = ort.InferenceSession(
            onnx_path, so, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
        self.get_logger().info(
            "depth_prior up: %s (%dx%d) provider=%s scale=%.2f station_prior=%s"
            % (onnx_path, self.W, self.H, self.sess.get_providers()[0],
               self.depth_scale, self.station_prior_enable))

        self._latest = None       # 최신 프레임(bgr)
        self._mode = "NORMAL"
        self._wheel_v = 0.0
        self._route_progress = None   # 현재 ego station(m) — station prior 산출용
        self._lat_ms = []         # 지연 로깅
        self._log_stamp = None

        self.fwd_pub = self.create_publisher(
            Float32, self.get_parameter("forward_topic").value, 10)
        self.prior_pub = self.create_publisher(
            Float32, self.get_parameter("prior_topic").value, 10) \
            if self.station_prior_enable else None
        self.create_subscription(
            Image, self.get_parameter("image_topic").value, self._on_image, 1)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, 10)
        self.create_subscription(
            String, self.get_parameter("model_mode_topic").value, self._on_mode, 10)
        self.create_subscription(Float32, "/route_progress", self._on_progress, 10)
        rate = max(0.5, float(self.get_parameter("process_rate_hz").value))
        self.create_timer(1.0 / rate, self._process)
        # 라이브 튜닝: ros2 param set /depth_prior_node depth_scale <v> (재빌드/재기동 없이 반영).
        self.add_on_set_parameters_callback(self._on_param)

    def _on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == "depth_scale":
                self.depth_scale = float(p.value)
                self.get_logger().info("depth_scale -> %.3f (live)" % self.depth_scale)
            elif p.name in ("roi_top_frac", "roi_bot_frac", "roi_xlo_frac", "roi_xhi_frac"):
                idx = {"roi_top_frac": 0, "roi_bot_frac": 1,
                       "roi_xlo_frac": 2, "roi_xhi_frac": 3}[p.name]
                self.roi = tuple(float(p.value) if i == idx else self.roi[i] for i in range(4))
        return SetParametersResult(successful=True)

    def _on_image(self, msg):
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        except ValueError:
            return
        if msg.encoding == "rgb8":
            arr = arr[:, :, ::-1]
        self._latest = arr[:, :, :3]

    def _on_wheel(self, msg):
        self._wheel_v = abs(float(msg.twist.twist.linear.x))

    def _on_mode(self, msg):
        self._mode = msg.data

    def _on_progress(self, msg):
        self._route_progress = float(msg.data)

    def _process(self):
        if self._latest is None:
            return
        if self.skip_on_lidar_only and "LIDAR_ONLY" in (self._mode or ""):
            return
        img = self._latest
        t0 = time.time()
        r = cv2.resize(img, (self.W, self.H))[:, :, ::-1].astype(np.float32) / 255.0
        x = np.ascontiguousarray(r.transpose(2, 0, 1)[None])
        disp = self.sess.run(None, {"img": x})[0][0, 0]
        depth = disp_to_depth(disp, self.min_depth, self.max_depth) * self.depth_scale
        h, w = depth.shape
        t, b, xl, xh = self.roi
        roi = depth[int(t * h):int(b * h), int(xl * w):int(xh * w)]
        fwd = float(np.median(roi)) if roi.size else float("nan")
        self.fwd_pub.publish(Float32(data=fwd))
        # 사용자 아키텍처: 정지선 없을 때 depth로 대략적 ego 종방향(=매칭 윈도우 중심) prior.
        #   prior_station = 현재 ego station(route_progress) + 전방 depth거리 = 다가오는 정지선 대략 station.
        #   정지선 통과(/landmark/pass) 시 hd_path가 정밀 리셋(이 prior는 윈도우만 좁힘).
        if (self.prior_pub is not None and self._route_progress is not None
                and math.isfinite(fwd)):
            self.prior_pub.publish(Float32(data=self._route_progress + fwd))
        self._lat_ms.append((time.time() - t0) * 1000.0)
        self._log_latency(fwd)

    def _log_latency(self, fwd):
        now = self.get_clock().now()
        if (self._log_stamp is not None
                and (now - self._log_stamp).nanoseconds * 1e-9 < 5.0):
            return
        self._log_stamp = now
        if self._lat_ms:
            self.get_logger().info(
                "depth_forward=%.1fm | infer %.0f/%.0fms(mean/max) n=%d wheel_v=%.2f mode=%s"
                % (fwd, np.mean(self._lat_ms), np.max(self._lat_ms),
                   len(self._lat_ms), self._wheel_v, self._mode))
            self._lat_ms = []


def main(args=None):
    rclpy.init(args=args)
    node = DepthPriorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
