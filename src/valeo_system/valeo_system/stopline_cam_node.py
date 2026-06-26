#!/usr/bin/env python3
# valeo_system — 전방 카메라 정지선 "통과" 백업 검출기 (Pi 정지선의 보험).
"""stopline_cam_node: 전방 카메라(/image_raw)에서 흰 횡(transverse)띠가 차 바로 앞 근거리
트리거 영역을 채우면 정지선 "통과"로 보고 /landmark/pass(stopline)를 발행한다. Pi UDP 정지선
(landmark_udp_node)과 **독립적인 백업** — Pi가 죽거나(카메라 busy·UDP 두절·오분류) 놓쳐도 종방향
앵커(정지선 리셋)를 잇는다. hd_path가 HD맵 매칭(on-route 8m)+쿨다운(5m)으로 두 소스를 자연 융합한다.

설계(거리/네트/플로우/호모그래피 없음 — 경량·캘리브 불필요):
  - 거리(미터)는 안 잰다. "통과 순간"만 잡는다 = 흰 횡띠가 **차 바로 앞 근거리 트리거 ROI**(화면
    하단-중앙)를 가로질러 채우는 순간. 정지선이 카메라 근거리에 오면 = ego가 그 정지선에 도달.
  - ★중앙 게이팅: ROI를 화면 **중앙 컬럼**으로 한정 + 그 행에서 흰 픽셀이 ROI 폭의 일정 비율 이상
    **연속**으로 이어져야(span) 인정 → 좌/대향 차로의 옆쪽 정지선은 중앙을 안 채워 무시.
  - ★회전 억제: |yaw rate|(/imu/data)가 임계 초과면 회전으로 보고 검출 OFF + 직후 turn_hold_s 동안
    억제(회전 중·직후 교차로 마킹 오검출 방지). 직선 정착 후 재개.
  - 누적(min_frames) + 쿨다운(cooldown_s)으로 한 정지선당 1이벤트.

★거짓 종방향 리셋 방지의 1차 방어가 이 노드의 중앙게이팅+회전억제, 2차가 hd_path on-route 매칭.
"""
import os

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String


def longest_true_run(row):
    """1-D bool 배열에서 가장 긴 연속 True 길이(px)."""
    best = run = 0
    for v in row:
        run = run + 1 if v else 0
        if run > best:
            best = run
    return best


def transverse_band(white):
    """트리거 ROI(중앙 컬럼) 흰 마스크에서 횡띠 강도 반환. (행커버리지 최대, 그 행의 연속 span비율).

    횡(가로)띠 = 한 행에서 흰 픽셀이 폭 전반에 연속으로 이어짐 → 커버리지·span 모두 큼.
    세로줄(크로스워크 줄무늬 가장자리)·작은 얼룩 → 행 커버리지/ span 낮음 → 배제.
    """
    if white.size == 0:
        return 0.0, 0.0
    cov = white.mean(axis=1)               # 행별 흰 비율
    r = int(cov.argmax())
    span = longest_true_run(white[r]) / float(white.shape[1])
    return float(cov[r]), float(span)


class StoplineCamNode(Node):
    def __init__(self):
        super().__init__("stopline_cam_node")
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("pass_topic", "/landmark/pass")
        # 근거리 트리거 ROI(이미지 비율): 하단-중앙. row 아래쪽=차 바로 앞, col 중앙=진행경로.
        self.declare_parameter("roi_row_top_frac", 0.80)   # 트리거 상단(근거리 시작)
        self.declare_parameter("roi_row_bot_frac", 0.97)   # 트리거 하단(차 바로 앞)
        self.declare_parameter("roi_col_lo_frac", 0.30)    # 중앙 게이팅: 좌
        self.declare_parameter("roi_col_hi_frac", 0.70)    # 중앙 게이팅: 우
        # 흰색(LAB): L>=l_min, |a-128|<=ab_tol, |b-128|<=ab_tol (중성·밝음). 실도로 튜닝.
        self.declare_parameter("white_l_min", 160)
        self.declare_parameter("white_ab_tol", 30)
        self.declare_parameter("band_cov_min", 0.40)       # 트리거 행 흰 커버리지
        self.declare_parameter("center_span_min", 0.60)    # ★중앙게이팅: 행 연속 span ≥ ROI폭의 이 비율
        self.declare_parameter("min_frames", 3)            # 연속 누적 프레임
        self.declare_parameter("cooldown_s", 1.5)          # 한 정지선당 1이벤트
        self.declare_parameter("process_rate_hz", 10.0)
        # ★회전 억제: |yaw rate|>이 값이면 회전 → 검출 OFF, 직후 turn_hold_s 동안도 억제.
        self.declare_parameter("turn_yaw_rate_thresh", 0.15)   # rad/s
        self.declare_parameter("turn_hold_s", 1.0)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.roi = (float(self.get_parameter("roi_row_top_frac").value),
                    float(self.get_parameter("roi_row_bot_frac").value),
                    float(self.get_parameter("roi_col_lo_frac").value),
                    float(self.get_parameter("roi_col_hi_frac").value))
        self.l_min = int(self.get_parameter("white_l_min").value)
        self.ab_tol = int(self.get_parameter("white_ab_tol").value)
        self.band_cov_min = float(self.get_parameter("band_cov_min").value)
        self.center_span_min = float(self.get_parameter("center_span_min").value)
        self.min_frames = int(self.get_parameter("min_frames").value)
        self.cooldown_s = float(self.get_parameter("cooldown_s").value)
        self.turn_yaw_rate_thresh = float(self.get_parameter("turn_yaw_rate_thresh").value)
        self.turn_hold_s = float(self.get_parameter("turn_hold_s").value)

        self._latest = None
        self._active = 0
        self._armed = True
        self._cooldown_until = -1e18
        self._turn_until = -1e18      # 이 시각까지 검출 억제(회전)

        self.pub = self.create_publisher(String, self.get_parameter("pass_topic").value, 10)
        self.create_subscription(Image, self.image_topic, self._on_image, 1)
        self.create_subscription(Imu, str(self.get_parameter("imu_topic").value),
                                 self._on_imu, 20)
        rate = max(1.0, float(self.get_parameter("process_rate_hz").value))
        self.create_timer(1.0 / rate, self._process)
        self.add_on_set_parameters_callback(self._on_param)
        self.get_logger().info(
            "stopline_cam up (백업 정지선 통과검출): %s, 중앙ROI col[%.2f,%.2f] row[%.2f,%.2f], "
            "band>=%.2f span>=%.2f, 회전억제 %.2frad/s+%.1fs"
            % (self.image_topic, self.roi[2], self.roi[3], self.roi[0], self.roi[1],
               self.band_cov_min, self.center_span_min, self.turn_yaw_rate_thresh, self.turn_hold_s))

    def _on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        live = {"white_l_min": ("l_min", int), "white_ab_tol": ("ab_tol", int),
                "band_cov_min": ("band_cov_min", float), "center_span_min": ("center_span_min", float),
                "turn_yaw_rate_thresh": ("turn_yaw_rate_thresh", float),
                "turn_hold_s": ("turn_hold_s", float), "cooldown_s": ("cooldown_s", float)}
        for p in params:
            if p.name in live:
                attr, cast = live[p.name]
                setattr(self, attr, cast(p.value))
        return SetParametersResult(successful=True)

    def _on_image(self, msg):
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        except ValueError:
            return
        if msg.encoding == "rgb8":
            arr = arr[:, :, ::-1]
        self._latest = arr[:, :, :3]

    def _on_imu(self, msg):
        if abs(float(msg.angular_velocity.z)) > self.turn_yaw_rate_thresh:
            self._turn_until = self._now() + self.turn_hold_s

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _white_roi(self, img):
        h, w = img.shape[:2]
        rt, rb, cl, ch = self.roi
        roi = img[int(rt * h):int(rb * h), int(cl * w):int(ch * w)]
        if roi.size == 0:
            return np.zeros((0, 0), dtype=bool)
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)
        L, A, B = lab[:, :, 0], lab[:, :, 1], lab[:, :, 2]
        return ((L >= self.l_min)
                & (np.abs(A.astype(int) - 128) <= self.ab_tol)
                & (np.abs(B.astype(int) - 128) <= self.ab_tol))

    def _process(self):
        if self._latest is None:
            return
        now = self._now()
        # ★회전 억제: 회전 중·직후엔 누적 리셋 + 검출 OFF
        if now < self._turn_until:
            self._active = 0
            return
        white = self._white_roi(self._latest)
        cov, span = transverse_band(white)
        # ★중앙게이팅: 흰 횡띠가 중앙 ROI를 가로질러 연속으로 채워야 인정
        is_band = cov >= self.band_cov_min and span >= self.center_span_min
        if is_band:
            self._active += 1
            if (self._armed and now >= self._cooldown_until
                    and self._active >= self.min_frames):
                self.pub.publish(String(data="stopline"))
                self._armed = False
                self._cooldown_until = now + self.cooldown_s
                self.get_logger().info(
                    "정지선 통과(백업): cov=%.2f span=%.2f -> /landmark/pass(stopline)" % (cov, span))
        else:
            self._active = 0
            if now >= self._cooldown_until:
                self._armed = True


def main(args=None):
    rclpy.init(args=args)
    node = StoplineCamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
