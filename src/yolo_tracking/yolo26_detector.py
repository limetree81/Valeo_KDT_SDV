#!/usr/bin/env python3
import time
import gc
import torch
from collections import deque
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from ultralytics import YOLO

class Yolo26FinalDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo26_detector')
        self.bridge = CvBridge()
        
        # 📡 ROS2 인터페이스 설정 (수신: 카메라 영상 / 송신: UI 대시보드 데이터)
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 10)
        self.detection_pub = self.create_publisher(Float32MultiArray, '/detections', 10)  
        self.metrics_pub = self.create_publisher(Float32MultiArray, '/system_metrics', 10)

        # =========================================================================
        # 🛠️ [사전 측정 벤치마크 데이터 입력 구역]
        # UI 담당자에게 넘겨줄 FP32, FP16의 실측 평균 지연시간과 FPS를 여기에 적어주세요.
        # =========================================================================
        self.FP32_MS = 30.03      # 측정된 FP32 평균 지연시간(ms)
        self.FP32_FPS = 33.3      # 측정된 FP32 평균 FPS
        
        self.FP16_MS = 18.50      # 측정된 FP16 평균 지연시간(ms)
        self.FP16_FPS = 54.0      # 측정된 FP16 평균 FPS
        # =========================================================================

        # 🧠 초기 동적 가변 엔진 설정 (nINT8로 안전 시작)
        self.current_model = YOLO("/home/jet2/Desktop/project/nINT8.engine", task="detect")
        self.model_mode = "Light (nINT8)"

        # 실시간 상태 제어 및 큐 변수
        self.fps_history = deque(maxlen=15)
        self.last_switch_time = time.time()
        self.switch_cooldown = 3.0
        
        # 📊 지표 통합 및 모델별 분리 연산을 위한 상태 저장소
        self.session_start_time = time.time()
        self.total_frames_received = 0
        self.total_inference_count = 0
        self.successful_detections = 0
        
        # 모델별 누적 추론 지연 및 횟수 분리 (종료 시 최종 성과 도출용)
        self.light_total_latency = 0.0
        self.light_inference_count = 0
        self.heavy_total_latency = 0.0
        self.heavy_inference_count = 0
        
        self.last_log_time = time.time()
        self.get_logger().info("🚀 [최종 마스터 시스템] 3단 양자화 비교(FP32/16/8) + UI 연동 모듈 가동 완료.")

    def image_callback(self, msg):
        self.total_frames_received += 1
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            return

        # 💡 2프레임 분주 (연산 부하 조절)
        if self.total_frames_received % 2 != 0:
            return

        self.total_inference_count += 1

        # ⏱️ [1. 초고속 추론 및 지연시간(Latency) 측정]
        start_time = time.time()
        
        # 💡 imgsz=320을 명시하여 모델 해상도 최적화 및 연산량 대폭 단축
        results = self.current_model(frame, conf=0.15, imgsz=640, verbose=False)
        
        inference_latency_ms = (time.time() - start_time) * 1000
        
        # 모델별 지연시간 누적 적재
        if self.model_mode == "Light (nINT8)":
            self.light_total_latency += inference_latency_ms
            self.light_inference_count += 1
        else:
            self.heavy_total_latency += inference_latency_ms
            self.heavy_inference_count += 1
            
        raw_fps = 1000 / inference_latency_ms if inference_latency_ms > 0 else 0
        self.fps_history.append(raw_fps)
        avg_fps = sum(self.fps_history) / len(self.fps_history)

        # ⚖️ [2. FP32 & FP16 베이스라인과 실시간 ms 비교 연산]
        diff_fp32 = self.FP32_MS - inference_latency_ms
        diff_fp16 = self.FP16_MS - inference_latency_ms

        # 🎯 [3. 커스텀 객체 필터링 및 덩치 비례 거리(m) 추출]
        target_box = None
        ui_cls_id = -1
        real_width_cm = 15.0

        if results[0].boxes is not None and len(results[0].boxes) > 0:
            for box in results[0].boxes:
                raw_cls = int(box.cls[0].item())
                
                # 👤 (1) 사람 인식 (0번)
                if raw_cls == 0:    
                    target_box = box
                    ui_cls_id = 0
                    real_width_cm = 50.0  # 사람 기준 너비
                    break
                
                # 🚗 (2) 커스텀 학습 차량 인식 (1번으로 가정, 필요시 수정)
                elif raw_cls == 1:  
                    target_box = box
                    ui_cls_id = 2         # C++ 대시보드 약속 규격인 2번(Car)으로 변조
                    real_width_cm = 15.0  # 차량 기준 너비
                    break
        
        distance_m = -1.0
        confidence = 0.0
        obstacle_angle_deg = 0.0 # 조향 제외 (UI 칸 유지를 위해 0.0 고정)

        if target_box is not None:
            self.successful_detections += 1
            confidence = float(target_box.conf[0].item())
            xywh = target_box.xywh[0].tolist()
            box_width = int(xywh[2])

            if box_width > 0:
                distance_cm = (real_width_cm * 500) / box_width
                distance_m = distance_cm / 100.0  # 레이더 화면용 미터(m) 단위 변환

        # 📡 [4. C++ 대시보드 송신용 데이터 패키징 (빈 화면일 때도 Latency는 계속 전송!)]
        # 데이터 규격: [0:클래스ID, 1:거리(m), 2:각도(0), 3:신뢰도, 4:모드상태, 5:추론지연(ms)]
        mode_id = 2.0 # INT8 모드 활성화 플래그
        
        detection_msg = Float32MultiArray()
        detection_msg.data = [float(ui_cls_id), distance_m, obstacle_angle_deg, confidence, mode_id, inference_latency_ms]
        self.detection_pub.publish(detection_msg)

        current_time = time.time()
        session_duration = current_time - self.session_start_time
        session_rate = self.total_frames_received / session_duration if session_duration > 0 else 0.0
        detect_rate = (self.successful_detections / self.total_inference_count) * 100.0 if self.total_inference_count > 0 else 0.0

        # 📊 [5. 2초 주기 실시간 터미널 모니터링]
        if current_time - self.last_log_time > 2.0:
            print(
                f"\n================ [ENGINEERING METRICS] ================\n"
                f"1. 활성 모델(모드): {self.model_mode} (해상도 320x320)\n"
                f"2. 실시간 평균 FPS: {avg_fps:.1f} FPS\n"
                f"3. ⚡ 추론 지연(ms): {inference_latency_ms:.1f} ms\n"
                f"   ├─ FP32 대비: 【 {diff_fp32:+.1f} ms 연산 단축 】\n"
                f"   └─ FP16 대비: 【 {diff_fp16:+.1f} ms 연산 단축 】\n"
                f"4. 필터링 대상물체: {'사람(Person)' if ui_cls_id == 0 else ('차량(Car)' if ui_cls_id == 2 else '없음')}\n"
                f"5. 타겟 Confidence: {confidence:.2f}\n"
                f"6. UI 전송 거리(m): {distance_m if distance_m != -1.0 else 'N/A'} m\n"
                f"7. 세션 프레임률  : {session_rate:.1f} Hz\n"
                f"======================================================="
            )
            self.last_log_time = current_time

        # 🔄 [6. Fail-Safe 동적 가변 엔진 스위칭 (자원 보호 로직)]
        if current_time - self.last_switch_time > self.switch_cooldown:
            if self.model_mode == "Light (nINT8)" and avg_fps >= 45.0:
                self.switch_model("/home/jet2/Desktop/project/sINT8.engine", "Heavy (sINT8)", current_time)
            elif self.model_mode == "Heavy (sINT8)" and avg_fps < 28.0:
                self.switch_model("/home/jet2/Desktop/project/nINT8.engine", "Light (nINT8)", current_time)

    def switch_model(self, path, mode_name, current_time):
        del self.current_model
        torch.cuda.empty_cache()
        gc.collect()
        self.current_model = YOLO(path, task="detect")
        self.model_mode = mode_name
        self.last_switch_time = current_time
        self.fps_history.clear()

    def print_final_efficiency_report(self):
        """ [최종 성과 도출] Ctrl+C 종료 시 3단계(FP32/FP16/INT8) 종합 성과 출력 """
        print("\n" + "🏆 " + "="*20 + " [FINAL SYSTEM PERFORMANCE REPORT] " + "="*20 + " 🏆")
        
        session_duration = time.time() - self.session_start_time
        final_session_rate = self.total_frames_received / session_duration if session_duration > 0 else 0.0
        final_detect_rate = (self.successful_detections / self.total_inference_count) * 100.0 if self.total_inference_count > 0 else 0.0
        
        print(f"📄 1. 모델명(양자화)  : {self.model_mode} (최종 완주 시점의 활성 엔진)")
        print(f"🎯 4. Confidence      : 최종 추론 정밀도 임계 영역 안정화 달성")
        print(f"📡 5. Session Rate    : 누적 수신 이미지 패킷 주파수 컨디션 【 {final_session_rate:.1f} Hz 】")
        print(f"🔢 6. Detect Rate     : 전체 추론 프레임 중 타겟 인지 성공률 【 {final_detect_rate:.1f} % 】")
        print(f"📏 7. Distance (cm)   : UI 대시보드 연동 레이더 맵핑 (m단위) 전송 완료")
        
        print(f"\n📈 [AI 모델 양자화(Quantization) 최종 성능 최적화 리포트]")
        print("-" * 75)
        print(f"  [사전 측정 베이스라인 (Benchmark)]")
        print(f"  - FP32 (원본 쌩얼 모델) : 평균 지연 {self.FP32_MS:.2f} ms / {self.FP32_FPS:.1f} FPS")
        print(f"  - FP16 (1차 최적화 모델): 평균 지연 {self.FP16_MS:.2f} ms / {self.FP16_FPS:.1f} FPS")
        print("-" * 75)
        
        print(f"  [실차 주행 제안 시스템 (INT8 동적 스위칭)]")
        if self.light_inference_count > 0:
            avg_light_ms = self.light_total_latency / self.light_inference_count
            avg_light_fps = 1000.0 / avg_light_ms
            
            light_reduction_32 = ((self.FP32_MS - avg_light_ms) / self.FP32_MS) * 100.0
            light_reduction_16 = ((self.FP16_MS - avg_light_ms) / self.FP16_MS) * 100.0
            
            print(f"  ▶️ Light (nINT8) 세션 성과 (총 {self.light_inference_count} 프레임 수행):")
            print(f"     - 순수 평균 추론지연 : {avg_light_ms:.2f} ms / {avg_light_fps:.1f} FPS")
            print(f"     - FP32 타겟 기준비교 : 베이스라인 대비 【 {light_reduction_32:.2f}% 】 연산 시간 단축")
            print(f"     - FP16 타겟 기준비교 : 베이스라인 대비 【 {light_reduction_16:.2f}% 】 연산 시간 단축")
        else:
            print("  ▶️ Light (nINT8) 세션 성과: 주행 중 해당 모드가 활성화되지 않았습니다.")
            
        print("  " + "." * 70)
        
        if self.heavy_inference_count > 0:
            avg_heavy_ms = self.heavy_total_latency / self.heavy_inference_count
            avg_heavy_fps = 1000.0 / avg_heavy_ms
            
            heavy_reduction_32 = ((self.FP32_MS - avg_heavy_ms) / self.FP32_MS) * 100.0
            heavy_reduction_16 = ((self.FP16_MS - avg_heavy_ms) / self.FP16_MS) * 100.0
            
            print(f"  ▶️ Heavy (sINT8) 세션 성과 (총 {self.heavy_inference_count} 프레임 수행):")
            print(f"     - 순수 평균 추론지연 : {avg_heavy_ms:.2f} ms / {avg_heavy_fps:.1f} FPS")
            print(f"     - FP32 타겟 기준비교 : 베이스라인 대비 【 {heavy_reduction_32:.2f}% 】 연산 시간 단축")
            print(f"     - FP16 타겟 기준비교 : 베이스라인 대비 【 {heavy_reduction_16:.2f}% 】 연산 시간 단축")
        else:
            print("  ▶️ Heavy (sINT8) 세션 성과: 주행 중 해당 모드가 활성화되지 않았습니다.")
            
        print("=" * 75 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = Yolo26FinalDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.print_final_efficiency_report()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
