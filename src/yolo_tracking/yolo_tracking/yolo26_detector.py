#!/usr/bin/env python3
import time
import gc
import torch
from collections import deque
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, Float32, String
from cv_bridge import CvBridge
from ultralytics import YOLO

class Yolo26FinalDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo26_detector')
        self.bridge = CvBridge()
        
        # 📡 ROS2 인터페이스 설정
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 10)
        self.mode_sub = self.create_subscription(String, '/model_mode', self.mode_callback, 10)

        self.detection_pub = self.create_publisher(Float32MultiArray, '/detections', 10)
        self.metrics_pub = self.create_publisher(Float32, '/system_metrics', 10)
        self.yolo_mode_pub = self.create_publisher(String, '/yolo_mode', 10)

        # ⏱️ 10Hz 상시 퍼블리싱 및 생존 감시 타이머
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.latest_data = Float32MultiArray()
        # [0:클래스, 1:거리(m), 2:각도, 3:신뢰도, 4:Fail-safe레벨, 5:지연시간(ms)]
        self.latest_data.data = [-1.0, -1.0, 0.0, 0.0, 1.0, 0.0]

        # =========================================================================
        # 🛠️ [수학 공식 연산용 상수 세팅]
        self.FOCAL_LENGTH = 716.0    # 렌즈 고유 초점 상수
        
        self.PERSON_WIDTH_CM = 50.0  # 보행자 평균 어깨 폭
        self.PERSON_HEIGHT_CM = 170.0 # 보행자 평균 키
        
        self.CAR_HEIGHT_CM = 150.0   # 차량 평균 높이
        # =========================================================================
        
        # 🛠️ 하드웨어 사전 벤치마크 성능 수치
        self.FP32_MS, self.FP32_FPS = 30.03, 33.3      
        self.FP16_MS, self.FP16_FPS = 18.50, 54.0      

        # 🛠️ 실차 주행 엔진 경로 맵핑
        # [2026-06-22] INT8 인식품질 부족 → FP16@640 전환(sFP16/nFP16, make_engine.py half=True 빌드,
        #   imgsz=640 일치). 정확도↑. ★주의: FP16은 INT8보다 GPU 무거움(FP16 18.5ms/54FPS 벤치) →
        #   GPU 압박 시 light(nFP16)·LIDAR_ONLY 전환·모드 플래핑 위험↑(INT8 택했던 이유). 모드 플래핑
        #   재발 시 INT8로 되돌리거나 light만 INT8 혼용 검토. INT8 경로(되돌리기용):
        #   heavy=sINT8_640.engine, light=nINT8_640.engine.
        self.model_paths = {
            "heavy": "/home/jet2/Desktop/project/sFP16.engine",
            "light": "/home/jet2/Desktop/project/nFP16.engine",
            "lidar_only": None
        }

        # 🧠 시스템 제어 및 상태 변수
        self.current_mode = "heavy"
        self.current_model = YOLO(self.model_paths["heavy"], task="detect")
        self.is_switching = False  

        self.fps_history = deque(maxlen=15)
        self.last_valid_distance = -1.0
        self.last_valid_angle = 0.0
        self.last_target_time = 0.0
        self.last_ui_cls_id = -1
        self.last_debug_val = 0  
        self.last_log_time = time.time()
        
        # 🛡️ 이중 Fail-safe 및 채터링 방어
        self.last_mode_msg_time = time.time()
        self.last_switch_time = time.time()
        self.switch_cooldown = 5.0 
        
        # 📊 실시간 KPI 누적 로그 변수
        self.session_start_time = time.time()
        self.total_frames_received = 0
        self.total_inference_count = 0
        self.successful_detections = 0
        self.light_total_latency, self.light_inference_count = 0.0, 0
        self.heavy_total_latency, self.heavy_inference_count = 0.0, 0
        
        self.get_logger().info("🚀 [통합 마스터] 초점 상수 공식 및 0.5m 단위 안정화 스텝 필터 가동.")

    def _execute_switch(self, new_mode, trigger_source="옵티마이저"):
        if new_mode != self.current_mode and not self.is_switching:
            self.is_switching = True
            start_swap_time = time.time()
            self.get_logger().info(f"🔄 [{trigger_source}] 운영 엔진 전환: {self.current_mode} ➡️ {new_mode}")

            if self.current_model is not None:
                del self.current_model
            torch.cuda.empty_cache()
            gc.collect()

            if new_mode == "lidar_only":
                self.current_model = None
            elif new_mode in self.model_paths:
                self.current_model = YOLO(self.model_paths[new_mode], task="detect")

            self.current_mode = new_mode
            self.last_switch_time = time.time()
            self.fps_history.clear()

            mode_msg = String()
            mode_msg.data = new_mode
            self.yolo_mode_pub.publish(mode_msg)

            swap_latency_ms = (time.time() - start_swap_time) * 1000
            self.get_logger().info(f"✅ [엔진 전환 완료] 소요 지연: 【 {swap_latency_ms:.2f} ms 】")
            self.is_switching = False

    def mode_callback(self, msg):
        self.last_mode_msg_time = time.time()
        self._execute_switch(msg.data, trigger_source="옵티마이저")

    def image_callback(self, msg):
        self.total_frames_received += 1
        if self.total_frames_received % 2 != 0 or self.is_switching:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        target_box, ui_cls_id, min_distance_m, debug_val = None, -1, float('inf'), 0
        inference_latency_ms, confidence = 0.0, 0.0
        target_angle_deg = 0.0

        if self.current_model is not None:
            try:
                self.total_inference_count += 1
                start_time = time.time()
                results = self.current_model(frame, conf=0.15, imgsz=640, verbose=False)
                inference_latency_ms = (time.time() - start_time) * 1000

                raw_fps = 1000 / inference_latency_ms if inference_latency_ms > 0 else 0
                self.fps_history.append(raw_fps)

                if self.current_mode == "light":
                    self.light_total_latency += inference_latency_ms
                    self.light_inference_count += 1
                elif self.current_mode == "heavy":
                    self.heavy_total_latency += inference_latency_ms
                    self.heavy_inference_count += 1

                if results[0].boxes is not None and len(results[0].boxes) > 0:
                    for box in results[0].boxes:
                        raw_cls = int(box.cls[0].item())
                        current_ui_cls_id = 0 if raw_cls == 0 else (2 if raw_cls == 1 else -1)

                        if current_ui_cls_id != -1:
                            x1, y1, x2, y2 = box.xyxy[0].tolist()
                            box_width = int(x2 - x1)
                            box_height = int(y2 - y1)
                            cx = (x1 + x2) / 2.0
                            angle_deg = (cx - 320.0) / 320.0 * 35.0  # C920 HFOV 70°, 중앙=0°, 좌=-35°, 우=+35°

                            if box_width > 0 and box_height > 0:
                                current_dist_m = float('inf')

                                # 👤 [공식 연산] 보행자
                                if current_ui_cls_id == 0:
                                    dist_w = ((self.PERSON_WIDTH_CM * self.FOCAL_LENGTH) / box_width) / 100.0
                                    dist_h = ((self.PERSON_HEIGHT_CM * self.FOCAL_LENGTH) / box_height) / 100.0

                                    raw_dist = min(dist_w, dist_h)
                                    current_dist_m = round(raw_dist * 2.0) / 2.0
                                    current_dist_m = max(0.5, current_dist_m)
                                    debug_val = box_height 

                                # 🚗 [공식 연산] 차량
                                elif current_ui_cls_id == 2:
                                    aspect_ratio = box_width / box_height
                                    real_width_cm = 450.0 if aspect_ratio > 1.5 else 180.0

                                    dist_w = ((real_width_cm * self.FOCAL_LENGTH) / box_width) / 100.0
                                    dist_h = ((self.CAR_HEIGHT_CM * self.FOCAL_LENGTH) / box_height) / 100.0

                                    raw_dist = min(dist_w, dist_h)
                                    current_dist_m = round(raw_dist * 2.0) / 2.0
                                    current_dist_m = max(0.5, current_dist_m)
                                    debug_val = box_width 

                                # 🎯 [타겟 갱신]
                                if current_dist_m < min_distance_m:
                                    min_distance_m, target_box, ui_cls_id = current_dist_m, box, current_ui_cls_id
                                    target_angle_deg = angle_deg
                                elif abs(current_dist_m - min_distance_m) <= 0.15 and current_ui_cls_id == 0:
                                    min_distance_m, target_box, ui_cls_id = current_dist_m, box, current_ui_cls_id
                                    target_angle_deg = angle_deg

            except Exception as e:
                # 한 프레임의 추론/박스연산 실패가 노드 전체를 죽이지 않게 이 프레임만 건너뛴다
                # (런치 respawn과 별개의 2차 방어: 일시적 CUDA/프레임 이상에 견딘다).
                self.get_logger().warn("inference/processing 프레임 skip: %s" % e, throttle_duration_sec=2.0)
                return
        # 📡 edge_optimizer 피드백
        metrics_msg = Float32()
        metrics_msg.data = float(inference_latency_ms)
        self.metrics_pub.publish(metrics_msg)

        # 🛡️ 타겟 홀드 필터 (0.5초 기억 장치)
        distance_m = -1.0
        if target_box is not None:
            self.successful_detections += 1
            confidence = float(target_box.conf[0].item())
            if min_distance_m <= 30.0: 
                distance_m = min_distance_m
                self.last_valid_distance = min_distance_m
                self.last_valid_angle = target_angle_deg
                self.last_ui_cls_id = ui_cls_id
                self.last_target_time = time.time()
                self.last_debug_val = int(debug_val)
            else:
                if self.last_valid_distance != -1.0:
                    distance_m, ui_cls_id = self.last_valid_distance, self.last_ui_cls_id
                    target_angle_deg = self.last_valid_angle
        else:
            if time.time() - self.last_target_time < 0.5 and self.last_valid_distance != -1.0:
                # 0.5초 이내에는 이전 타겟을 기억함
                distance_m, ui_cls_id = self.last_valid_distance, self.last_ui_cls_id
                target_angle_deg = self.last_valid_angle
            else:
                # 🚨 [버그 해결] 0.5초가 지나면 거리뿐만 아니라 타겟 ID와 픽셀값도 전부 머릿속에서 완전히 지웁니다!
                distance_m, self.last_valid_distance = -1.0, -1.0 
                self.last_ui_cls_id = -1
                ui_cls_id = -1
                self.last_debug_val = 0

        mode_level = 1.0 if self.current_mode == "heavy" else (2.0 if self.current_mode == "light" else 3.0)
        self.latest_data.data = [float(ui_cls_id), distance_m, target_angle_deg, confidence, mode_level, inference_latency_ms]

        # 💡 [터미널 UI 개선] 현재 루프의 최종 `ui_cls_id`를 기준으로 이름을 이쁘게 세팅
        if ui_cls_id == 0:
            target_obj_name = "👤 보행자 (Person)"
        elif ui_cls_id == 2:
            target_obj_name = "🚗 차량 (Car)"
        else:
            target_obj_name = "❌ 없음 (None)"

        # 📊 2초 주기 터미널 출력
        current_time = time.time()
        if current_time - self.last_log_time > 2.0:
            avg_fps = sum(self.fps_history) / len(self.fps_history) if self.fps_history else 0.0
            
            # 객체가 없을 때는 픽셀값과 거리를 N/A나 -- 로 깔끔하게 처리
            dist_str = f"{distance_m} m" if distance_m != -1.0 else "N/A"
            pixel_str = f"【 {self.last_debug_val} px 】" if self.last_debug_val != 0 else "【 -- px 】"
            
            print(
                f"\n================ [SYSTEM INTEGRATION METRICS] ================\n"
                f"1. 시스템 운영 모드 : {self.current_mode.upper()} (Level {int(mode_level)})\n"
                f"2. ⚡ 비전 추론 지연: {inference_latency_ms:.1f} ms ({avg_fps:.1f} FPS)\n"
                f"3. 🎯 타겟 인식 객체: {target_obj_name}\n"
                f"4. 📏 공식 연산 거리: {dist_str} (0.5m 단위 안정화 출력)\n"
                f"▶️ [픽셀 모니터] 활성 타겟 픽셀(px) : {pixel_str}\n"
                f"=============================================================="
            )
            self.last_log_time = current_time

    def timer_callback(self):
        self.detection_pub.publish(self.latest_data)
        mode_msg = String()
        mode_msg.data = self.current_mode
        self.yolo_mode_pub.publish(mode_msg)
        
        if time.time() - self.last_mode_msg_time > 3.0:
            if time.time() - self.last_switch_time > self.switch_cooldown:
                if self.current_mode == "lidar_only":
                    self._execute_switch("light", trigger_source="독자 안전망")
                else:
                    avg_fps = sum(self.fps_history) / len(self.fps_history) if self.fps_history else 0.0
                    if self.current_mode == "light" and avg_fps >= 45.0:
                        self._execute_switch("heavy", trigger_source="독자 안전망")
                    elif self.current_mode == "heavy" and avg_fps < 28.0:
                        self._execute_switch("light", trigger_source="독자 안전망")

    def print_final_efficiency_report(self):
        print("\n🏆 ==================== [FINAL SYSTEM PERFORMANCE REPORT] ==================== 🏆")
        print(f"📄 1. 최종 인게이지먼트 완주 모델 : {self.current_mode.upper()}")
        print(f"\n📈 [AI 모델 양자화(Quantization) 최종 벤치마크 최적화 성과]")
        print("-" * 75)
        print(f"  [하드웨어 사전 벤치마크 세션 수치]")
        print(f"  - 원본 PyTorch FP32 엔진 : 지연 {self.FP32_MS:.2f} ms / {self.FP32_FPS:.1f} FPS")
        print(f"  - 가속화 TensorRT FP16 엔진: 지연 {self.FP16_MS:.2f} ms / {self.FP16_FPS:.1f} FPS")
        print("-" * 75)
        
        if self.light_inference_count > 0:
            avg_light_ms = self.light_total_latency / self.light_inference_count
            avg_light_fps = 1000.0 / avg_light_ms if avg_light_ms > 0 else 0
            light_reduction_32 = ((self.FP32_MS - avg_light_ms) / self.FP32_MS) * 100.0
            print(f"  ▶️ Light (nINT8) 세션 주행 결과:")
            print(f"     - 실측 평균 연산지연 : {avg_light_ms:.2f} ms / {avg_light_fps:.1f} FPS")
            print(f"     - 연산 단축 효율 지표: FP32 베이스라인 대비 【 {light_reduction_32:.2f}% 】 속도 대폭 개선")
        
        if self.heavy_inference_count > 0:
            avg_heavy_ms = self.heavy_total_latency / self.heavy_inference_count
            avg_heavy_fps = 1000.0 / avg_heavy_ms if avg_heavy_ms > 0 else 0
            heavy_reduction_32 = ((self.FP32_MS - avg_heavy_ms) / self.FP32_MS) * 100.0
            print(f"  ▶️ Heavy (sINT8) 세션 주행 결과:")
            print(f"     - 실측 평균 연산지연 : {avg_heavy_ms:.2f} ms / {avg_heavy_fps:.1f} FPS")
            print(f"     - 연산 단축 효율 지표: FP32 베이스라인 대비 【 {heavy_reduction_32:.2f}% 】 속도 대폭 개선")
        print("=" * 75 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = Yolo26FinalDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_final_efficiency_report()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
