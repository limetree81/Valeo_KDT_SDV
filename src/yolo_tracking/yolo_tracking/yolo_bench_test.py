#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from ultralytics import YOLO

class YoloBenchTestNode(Node):
    def __init__(self):
        super().__init__('yolo_bench_test')
        self.bridge = CvBridge()
        
        # 📡 외부 camera_node 영상 구독
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 10)
        
        # ====================================================================
        # 🛠️ [실험 세팅 메뉴] 주석을 풀어서 원하는 실험 환경을 세팅하세요!
        # ====================================================================
        
        # [실험 A & B] 모델 선택 (주석 해제하여 사용)
        self.target_model_path = "/home/jet2/Desktop/project/sFP32.engine"  # Exp A: FP32
        # self.target_model_path = "/home/jet2/Desktop/project/sFP16.engine"  # Exp A: FP16
        # self.target_model_path = "/home/jet2/Desktop/project/sINT8.engine"  # Exp A & B: Heavy (sINT8)
        # self.target_model_path = "/home/jet2/Desktop/project/nINT8.engine"  # Exp B: Light (nINT8)

        # [실험 C] 입력 해상도 선택 (640, 416, 320 중 택 1)
        self.target_imgsz = 640 
        
        # ====================================================================

        self.get_logger().info(f"🧪 [실험 가동] 모델: {self.target_model_path} | 해상도: {self.target_imgsz}x{self.target_imgsz}")
        self.model = YOLO(self.target_model_path, task="detect")
        
        # 📊 통계 연산용 변수
        self.total_latency_ms = 0.0
        self.inference_count = 0
        self.frame_count = 0
        self.max_test_frames = 900  # 10초 분량(30fps 기준) 측정 후 자동 종료
        
        self.get_logger().info("🎯 실험 대기 중... camera_node 영상 수신 시 자동 측정을 시작합니다.")

    def image_callback(self, msg):
        self.frame_count += 1
        if self.frame_count % 2 != 0:
            return  # 본 주행과 동일하게 2프레임 분주

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        # ⏱️ 순수 추론 지연시간(ms) 측정 (해상도 동적 적용)
        start_time = time.time()
        results = self.model(cv_image, conf=0.15, imgsz=self.target_imgsz, verbose=False)
        latency_ms = (time.time() - start_time) * 1000

        self.total_latency_ms += latency_ms
        self.inference_count += 1

        if self.inference_count % 30 == 0:
            current_avg = self.total_latency_ms / self.inference_count
            self.get_logger().info(f"⏱️ [진행률: {self.inference_count}/{self.max_test_frames}] 누적 평균 지연: {current_avg:.2f} ms")

        # 지정된 프레임 수 도달 시 자동 종료 및 리포트 출력
        if self.inference_count >= self.max_test_frames:
            self.get_logger().info("✅ 목표 측정치 도달! 실험을 종료하고 리포트를 산출합니다.")
            raise SystemExit  # 안전한 종료 유도

    def print_final_report(self):
        print("\n" + "🔥"*25)
        print("📊 [VALEO PROJECT - FINAL BENCHMARK REPORT]")
        print("🔥"*25)
        print(f"📂 테스트 모델   : {self.target_model_path}")
        print(f"🖥️ 입력 해상도   : {self.target_imgsz} x {self.target_imgsz}")
        
        if self.inference_count > 0:
            final_avg_latency = self.total_latency_ms / self.inference_count
            final_fps = 1000.0 / final_avg_latency if final_avg_latency > 0 else 0
            
            print(f"⏱️ 평균 추론 지연: 【 {final_avg_latency:.2f} ms 】")
            print(f"🚀 평균 프레임율 : 【 {final_fps:.2f} FPS 】")
            print(f"🔢 유효 추론 횟수: {self.inference_count} 프레임")
            print("-" * 50)
            print("💡 이 수치를기록하세요!")
        else:
            print("❌ 수신된 영상이 없어 통계를 낼 수 없습니다.")
        print("="*50 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = YoloBenchTestNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass  # 자동 종료 처리
    except KeyboardInterrupt:
        pass
    finally:
        node.print_final_report()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()