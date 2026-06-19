#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""stopline_prior_node: 정면 카메라 정지선 검출 + sparse optical flow 거리 prior (item 4).

정면(YOLO) 카메라 /image_raw에서 정지선을 고전 CV(LAB 흰색 임계 + 가로 엣지/Hough)로
검출하고, 검출된 선 위 점들을 sparse LK optical flow로 프레임 간 추적해 그 정지선까지의
대략 거리 Z를 추정한다. 스케일은 차속(엔코더 /wheel/odom)으로 복원한다:

  지면 위 거리 Z의 점은 수평선에서 ρ = f·H/Z 만큼 아래에 맺힌다(핀홀+평지). 차가 b=v·dt
  전진하면 dρ = ρ·v·dt/Z 만큼 아래로 흐른다 → Z = ρ·v·dt/Δρ. f·H(초점거리·카메라높이)가
  소거되어 카메라 캘리브 없이 차속만으로 스케일이 복원된다(차체가 낮아 멀면 거칠다).

그 거리로 "HD 정지선 station 기준 내가 약 Z m 앞"이라는 종방향 prior(현재 route station + Z)를
/landmark/station_prior(Float32, m)로 발행해 hd_path_node(item 3)의 랜드마크 리셋 윈도우를
좁힌다. 정밀은 요구하지 않는다.

★GPU 절약(YOLO26 동시 실행, 과부하 이력): 저주기(process_rate_hz)로, 하단 ROI만, sparse
flow만 돌린다. dense flow·depth network 금지. /model_mode가 과부하(lidar_only)면 쉰다.
★UNVERIFIED: 실 카메라/rosbag 없이는 임계·부호·스케일 미검증 — 실 영상으로 튜닝 필요.
거리 공식은 단위테스트로 부호/스케일만 잠금.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String

try:
    import cv2
    from cv_bridge import CvBridge
    _CV_OK = True
except Exception:   # pragma: no cover - 카메라 없는 환경에서 import만 실패해도 노드는 뜬다
    _CV_OK = False


def stopline_distance_from_flow(rho_px, drho_px, speed_mps, dt_s):
    """Z = ρ·v·dt / Δρ (스케일은 차속으로 복원). 입력이 비물리적(Δρ≤0, v≤0, ρ≤0)이면 None.

    ρ(rho_px)=정지선의 수평선 아래 픽셀 오프셋, Δρ(drho_px)=프레임 간 그 오프셋 증가(접근 시 +).
    pure function이라 카메라 없이 부호/스케일을 단위테스트한다."""
    if drho_px <= 0.0 or speed_mps <= 0.0 or rho_px <= 0.0 or dt_s <= 0.0:
        return None
    return rho_px * speed_mps * dt_s / drho_px


def detect_stopline_row(bgr, roi_top_frac, white_l_min, white_ab_tol,
                        min_line_frac, max_tilt_deg):
    """정면 영상에서 정지선 후보의 (이미지 행 y, 신뢰도[총 선길이/너비]) 반환, 없으면 None.

    하단 ROI에서 LAB 흰색 임계 → Canny → HoughLinesP로 거의 수평인 선분을 모아 가장 강한
    행 군집을 정지선으로 본다. (UNVERIFIED — 임계는 실 영상 튜닝 필요.)"""
    h, w = bgr.shape[:2]
    y0 = int(h * roi_top_frac)
    roi = bgr[y0:, :]
    lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)
    L, A, B = cv2.split(lab)
    white = ((L >= white_l_min)
             & (np.abs(A.astype(int) - 128) <= white_ab_tol)
             & (np.abs(B.astype(int) - 128) <= white_ab_tol)).astype(np.uint8) * 255
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    edges = cv2.Canny(white, 50, 150)
    lines = cv2.HoughLinesP(edges, 1, math.pi / 180.0, threshold=40,
                            minLineLength=int(w * min_line_frac), maxLineGap=20)
    if lines is None:
        return None
    rows = []          # (weighted row, length)
    for x1, y1, x2, y2 in lines[:, 0, :]:
        ang = abs(math.degrees(math.atan2(y2 - y1, x2 - x1)))
        if min(ang, 180.0 - ang) <= max_tilt_deg:   # near-horizontal
            length = math.hypot(x2 - x1, y2 - y1)
            rows.append(((y1 + y2) * 0.5 + y0, length))   # back to full-image row
    if not rows:
        return None
    # 가장 아래(가까운) 강한 행을 정지선으로: 길이 가중 + 행이 큰 쪽 선호.
    rows.sort(key=lambda r: r[0])
    best_row, total_len = max(rows, key=lambda r: r[1])
    conf = sum(l for _, l in rows) / float(w)
    return best_row, conf


class StoplinePriorNode(Node):
    def __init__(self):
        super().__init__("stopline_prior_node")
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("route_progress_topic", "/route_progress")
        self.declare_parameter("model_mode_topic", "/model_mode")
        self.declare_parameter("prior_topic", "/landmark/station_prior")
        self.declare_parameter("process_rate_hz", 4.0)       # 저주기(GPU 절약)
        self.declare_parameter("horizon_row_frac", 0.5)      # 수평선 행(주점 cy≈h/2)
        self.declare_parameter("roi_top_frac", 0.55)         # 하단 ROI 시작(도로 앞)
        self.declare_parameter("white_l_min", 180)           # LAB L 흰색 하한
        self.declare_parameter("white_ab_tol", 18)           # a,b 중립 허용
        self.declare_parameter("min_line_frac", 0.25)        # 정지선 최소 길이(이미지 너비 비)
        self.declare_parameter("max_tilt_deg", 12.0)         # 수평 허용 기울기
        self.declare_parameter("min_speed_mps", 0.2)         # 이보다 느리면 거리추정 불가(baseline 0)
        self.declare_parameter("min_conf", 0.3)              # 정지선 신뢰도 하한
        self.declare_parameter("max_prior_distance_m", 20.0) # 이보다 멀면 거칠어 발행 안 함
        self.declare_parameter("downscale", 0.5)             # 처리 해상도 축소(GPU 절약)

        self.horizon_frac = float(self.get_parameter("horizon_row_frac").value)
        self.roi_top_frac = float(self.get_parameter("roi_top_frac").value)
        self.white_l_min = int(self.get_parameter("white_l_min").value)
        self.white_ab_tol = int(self.get_parameter("white_ab_tol").value)
        self.min_line_frac = float(self.get_parameter("min_line_frac").value)
        self.max_tilt_deg = float(self.get_parameter("max_tilt_deg").value)
        self.min_speed = float(self.get_parameter("min_speed_mps").value)
        self.min_conf = float(self.get_parameter("min_conf").value)
        self.max_prior = float(self.get_parameter("max_prior_distance_m").value)
        self.downscale = float(self.get_parameter("downscale").value)
        rate = float(self.get_parameter("process_rate_hz").value)
        self._min_interval = 1.0 / rate if rate > 0 else 0.25

        self._speed = 0.0
        self._station = None
        self._paused = False         # /model_mode 과부하 시 쉰다
        self._latest_img = None      # 최신 프레임(타이머가 저주기로 소비)
        self._prev_gray = None
        self._prev_pts = None        # 직전 프레임 정지선 위 추적점 (Nx1x2)
        self._prev_rows = None       # 그 점들의 행
        self._last_t = None

        self.pub = self.create_publisher(Float32, self.get_parameter("prior_topic").value, 10)
        self.create_subscription(Odometry, self.get_parameter("wheel_odom_topic").value,
                                 self._on_odom, 10)
        self.create_subscription(Float32, self.get_parameter("route_progress_topic").value,
                                 self._on_progress, 10)
        self.create_subscription(String, self.get_parameter("model_mode_topic").value,
                                 self._on_model_mode, 10)

        if not _CV_OK:
            self.get_logger().error("cv2/cv_bridge 불가 — stopline_prior 비활성(노드는 idle).")
            return
        self.bridge = CvBridge()
        self.create_subscription(Image, self.get_parameter("image_topic").value,
                                 self._on_image, 1)
        self.create_timer(self._min_interval, self._process)
        self.get_logger().warn(
            "stopline_prior up (UNVERIFIED, 실영상 튜닝 필요): rate=%.1fHz, ROI top=%.2f, "
            "prior<%.0fm" % (rate, self.roi_top_frac, self.max_prior))

    def _on_odom(self, msg):
        self._speed = float(msg.twist.twist.linear.x)

    def _on_progress(self, msg):
        self._station = float(msg.data)

    def _on_model_mode(self, msg):
        # GPU 과부하 단계에선 쉰다(YOLO 우선). heavy/light면 동작, lidar_only면 정지.
        self._paused = (msg.data == "lidar_only")

    def _on_image(self, msg):
        self._latest_img = msg   # 타이머가 저주기로 처리(매 프레임 처리 금지 = GPU 절약)

    def _process(self):
        if self._paused or self._latest_img is None or self._station is None:
            return
        if self._speed < self.min_speed:   # baseline 없음 -> 거리추정 불가
            self._prev_gray = None
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        msg = self._latest_img
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        if self.downscale != 1.0:
            bgr = cv2.resize(bgr, None, fx=self.downscale, fy=self.downscale)
        h = bgr.shape[0]
        horizon = h * self.horizon_frac
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        det = detect_stopline_row(bgr, self.roi_top_frac, self.white_l_min,
                                  self.white_ab_tol, self.min_line_frac, self.max_tilt_deg)

        # sparse LK로 직전 프레임 정지선 점들을 추적 -> Δρ(접근 시 +)
        if (self._prev_gray is not None and self._prev_pts is not None
                and len(self._prev_pts) > 0 and self._last_t is not None):
            dt = now - self._last_t
            nxt, st, _ = cv2.calcOpticalFlowPyrLK(self._prev_gray, gray,
                                                  self._prev_pts, None)
            good = st.reshape(-1) == 1
            if dt > 0.0 and np.count_nonzero(good) >= 5:
                new_rows = nxt.reshape(-1, 2)[good, 1]
                old_rows = self._prev_rows[good]
                drho = float(np.median(new_rows - old_rows))          # 픽셀 행 증가
                rho = float(np.median(old_rows) - horizon)            # 수평선 아래 오프셋
                Z = stopline_distance_from_flow(rho, drho, self._speed, dt)
                if Z is not None and Z <= self.max_prior:
                    out = Float32()
                    out.data = float(self._station + Z)   # HD 정지선 prior station
                    self.pub.publish(out)

        # 다음 추적을 위해 이번 프레임 정지선 위 점을 새로 잡는다(검출됐을 때만).
        self._prev_gray, self._prev_pts, self._prev_rows, self._last_t = None, None, None, now
        if det is not None and det[1] >= self.min_conf:
            row = det[0]   # detection ran on the (already downscaled) frame -> processed coords
            band = max(2, int(0.02 * h))
            mask = np.zeros(gray.shape, np.uint8)
            y_lo, y_hi = max(0, int(row - band)), min(h, int(row + band))
            mask[y_lo:y_hi, :] = 255
            pts = cv2.goodFeaturesToTrack(gray, maxCorners=40, qualityLevel=0.01,
                                          minDistance=7, mask=mask)
            if pts is not None and len(pts) >= 5:
                self._prev_gray = gray
                self._prev_pts = pts.astype(np.float32)
                self._prev_rows = pts.reshape(-1, 2)[:, 1]
                self._last_t = now


def main(args=None):
    rclpy.init(args=args)
    node = StoplinePriorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
