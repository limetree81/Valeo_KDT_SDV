#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray
from cv_bridge import CvBridge
from ultralytics import YOLO

class YoloBenchTestNode(Node):
    def __init__(self):
        super().__init__('yolo_bench_test')
        self.bridge = CvBridge()
        
        # 📡 외부 camera_node 영상 구독
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 10)
        self.detection_pub = self.create_publisher(Int32MultiArray, '/detections', 10)

        # 🛠️ [실험 설정 가이드] 테스트할 모델 경로를 여기에 하나씩 넣으면서 각각 실행하세요!
        # 예시: "yolov8n.pt" (FP32) / "yolov8n_fp16.engine" (FP16) / "nINT8.engine" (INT8)
        self.target_model_path = "/home/jet2/Desktop/project/sFP32.engine"
        
        self.get_logger().info(f"🧪 [실험 모드] 모델 로딩 중: {self.target_model_path}")
        self.model = YOLO(self.target_model_path, task="detect")
        
        # 📊 통계 연산용 변수 (누적 합산 방식)
        self.total_latency_ms = 0.0
        self.inference_count = 0
        self.frame_count = 0
        
        self.get_logger().info("🎯 실험 대기 중... camera_node를 켜면 측정을 시작합니다. (종료 시 평균ms 출력)")

    def image_callback(self, msg):
        self.frame_count += 1
        if self.frame_count % 2 != 0:
            return  # 본 주행과 동일하게 2프레임 분주 조건 처리

        # ⏱️ 순수 추론 지연시간(ms) 측정
        start_time = time.time()
        results = self.model(self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'), conf=0.15, verbose=False)
        latency_ms = (time.time() - start_time) * 1000

        # 데이터 누적
        self.total_latency_ms += latency_ms
        self.inference_count += 1

        # 실시간 모니터링 출력 (현재 프레임 수치)
        if self.inference_count % 30 == 0:
            current_avg = self.total_latency_ms / self.inference_count
            self.get_logger().info(f"⏱️ [RUNNING] 현재 누적 평균 지연: {current_avg:.2f} ms (추론 횟수: {self.inference_count})")

        # 제어 토픽 구조 유지 발행
        if results[0].boxes is not None and len(results[0].boxes) > 0:
            box = results[0].boxes[0]
            detection_msg = Int32MultiArray()
            detection_msg.data = [int(box.cls[0].item()), int(box.xywh[0][0]), int(box.xywh[0][1])]
            self.detection_pub.publish(detection_msg)

    def print_final_report(self):
        """ Ctrl+C로 종료될 때 호출되어 최종 정답 평균값을 내주는 함수 """
        print("\n" + "="*50)
        print("📊 [최종 실험 결과 리포트] 분석 완료")
        print(f"📂 테스트 모델 경로 : {self.target_model_path}")
        if self.inference_count > 0:
            final_avg_latency = self.total_latency_ms / self.inference_count
            final_fps = 1000.0 / final_avg_latency
            print(f"⏱️ 최종 평균 추론 지연: {final_avg_latency:.4f} ms")
            print(f"🚀 계산된 평균 프레임  : {final_fps:.2f} FPS")
            print(f"🔢 총 유효 추론 프레임 : {self.inference_count} 장")
        else:
            print("❌ 수신된 이미지 데이터가 없어 통계를 낼 수 없습니다.")
        print("="*50 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = YoloBenchTestNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        # 종료 시점에 리포트 강제 출력
        node.print_final_report()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
