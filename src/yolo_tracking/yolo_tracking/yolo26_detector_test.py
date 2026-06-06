#!/usr/bin/env python3
import cv2
import time
import gc
import torch
from collections import deque
from ultralytics import YOLO

# 💡 ROS2 필수 라이브러리 및 예외 종료 처리 임포트
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32

class Yolo26DetectorNode(Node):
    def __init__(self):
        super().__init__('yolo26_detector')
        
        # 📡 [ROS2 인터페이스] 아키텍처 표 규격에 맞춘 토픽 발행러 정의
        self.detection_pub = self.create_publisher(Int32MultiArray, '/detections', 10)
        self.metrics_pub = self.create_publisher(Float32, '/system_metrics', 10)
        
        self.get_logger().info("🚀 [FPS 기준 제어] YOLO26 동적 ROS2 시스템을 시작합니다. (종료 키: q)")

        # 1. 초기 모델 설정 (가볍고 빠른 nINT8로 시작)
        self.current_model = YOLO("/home/jet2/Desktop/project/nINT8.engine", task="detect")
        self.model_mode = "Light (nINT8)"

        # 2. 카메라 및 해상도 세팅
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        # 📊 FPS 이동 평균 필터를 위한 변수
        self.fps_history = deque(maxlen=15)     # 최근 15프레임의 FPS를 저장해서 평균냄
        self.last_switch_time = time.time()     # 마지막 모드 변경 시점
        self.switch_cooldown = 3.0              # 모드 변경 후 3초간 고정 (쿨타임)

        self.frame_count = 0
        self.annotated_frame = None

        # ⏱️ ROS2 고주기 타이머 (0.005초 주기로 체크)
        self.timer = self.create_timer(0.005, self.process_loop)

    def process_loop(self):
        """ 프레임을 읽고 추론 및 q 키 입력을 감시하는 코어 핸들러 """
        ret, frame = self.cap.read()
        if not ret: 
            return
        
        self.frame_count += 1
        
        # 💡 2프레임당 1번 추론 (제슨 부하 경감 시점의 q 키 입력 체크)
        if self.frame_count % 2 != 0:
            if self.annotated_frame is not None:
                cv2.imshow("YOLO26 FPS Switch Monitor", self.annotated_frame)
            
            # 💡 [핵심 추가] 추론 안 하는 프레임에서도 q 키를 누르면 즉시 강제 종료 강제 예외 발생
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.get_logger().warn("👋 사용자가 'q' 키를 눌러 시스템을 종료합니다.")
                raise KeyboardInterrupt
            return

        # --- ⏱️ 실시간 순수 FPS 측정 ---
        start_time = time.time()
        
        # [사각지대 보정 융합] .track 기능과 conf=0.15 사양 반영
        results = self.current_model.track(frame, persist=True, tracker="bytetrack.yaml", conf=0.15, verbose=False)
        
        latency = (time.time() - start_time) * 1000  # ms 단위 지연시간
        
        # 📡 [토픽 발행 1] 지연시간 /system_metrics 발행
        metrics_msg = Float32()
        metrics_msg.data = latency
        self.metrics_pub.publish(metrics_msg)
        
        # 지연 시간을 바탕으로 현재 프레임의 실시간 FPS 계산
        raw_fps = 1000 / latency if latency > 0 else 0
        
        # 💡 평균 FPS 구하기
        self.fps_history.append(raw_fps)
        avg_fps = sum(self.fps_history) / len(self.fps_history)
        # ----------------------------------------

        current_time = time.time()
        
        # 쿨타임(3초)이 지났을 때만 FPS 조건을 검사함
        if current_time - self.last_switch_time > self.switch_cooldown:
            
            # 🍏 조건 1: 현재 Light 모드인데 '평균 FPS'가 45 이상 -> Heavy(sINT8)로 승격!
            if self.model_mode == "Light (nINT8)" and avg_fps >= 45.0:
                self.get_logger().info(f"🍏 [sINT8 승격] 평균 FPS 안정화 확인 ({avg_fps:.1f} FPS) -> Heavy 모드 전환")
                del self.current_model
                torch.cuda.empty_cache()
                gc.collect()
                
                self.current_model = YOLO("/home/jet2/Desktop/project/sINT8.engine", task="detect")
                self.model_mode = "Heavy (sINT8)"
                self.last_switch_time = current_time
                self.fps_history.clear()
                
            # ⚠️ 조건 2: 현재 Heavy 모드인데 '평균 FPS'가 28 미만 -> Light(nINT8)로 대피!
            elif self.model_mode == "Heavy (sINT8)" and avg_fps < 28.0:
                self.get_logger().warn(f"⚠️ [nINT8 대피] 프레임 드롭 감지 ({avg_fps:.1f} FPS) -> 안전 모드 전환")
                del self.current_model
                torch.cuda.empty_cache()
                gc.collect()
                
                self.current_model = YOLO("/home/jet2/Desktop/project/nINT8.engine", task="detect")
                self.model_mode = "Light (nINT8)"
                self.last_switch_time = current_time
                self.fps_history.clear()

        # 📡 [토픽 발행 2] 객체 검출 좌표 발행
        if results[0].boxes is not None and len(results[0].boxes) > 0:
            box = results[0].boxes[0]
            cls_id = int(box.cls[0].item())
            xywh = box.xywh[0].tolist()
            x_center = int(xywh[0])
            y_center = int(xywh[1])

            detection_msg = Int32MultiArray()
            detection_msg.data = [cls_id, x_center, y_center]
            self.detection_pub.publish(detection_msg)

        # --- ✍️ OSD 글자 렌더링 파트 ---
        color = (0, 255, 0) if "sINT8" in self.model_mode else (0, 0, 255)
        cv2.putText(frame, f"MODE: {self.model_mode}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.putText(frame, f"Avg FPS: {avg_fps:.1f}", (20, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        # 쿨타임 락 타임 표시
        cooldown_left = max(0.0, self.switch_cooldown - (current_time - self.last_switch_time))
        if cooldown_left > 0:
            cv2.putText(frame, f"Lock: {cooldown_left:.1f}s", (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        # 객체 인식 결과 바운딩 박스 그리기 및 화면 출력
        self.annotated_frame = results[0].plot(img=frame)
        cv2.imshow("YOLO26 FPS Switch Monitor", self.annotated_frame)
        
        # 💡 [핵심 추가] 추론을 마친 프레임 시점에서도 q 키를 누르면 강제 인터럽트 발생
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.get_logger().warn("👋 사용자가 'q' 키를 눌러 시스템을 종료합니다.")
            raise KeyboardInterrupt

    def destroy_node(self):
        """ 종료 시 카메라 자원 해제 및 모든 GUI OpenCV 팝업 창 클리어 """
        self.get_logger().info("🔒 카메라 자원을 안전하게 반납하고 윈도우 창을 닫습니다.")
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Yolo26DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        # q 키를 눌렀을 때 터미널에 지저분한 에러 트레이스 없이 깔끔하게 통과 처리
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
