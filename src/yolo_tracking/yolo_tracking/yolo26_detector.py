#!/usr/bin/env python3
import cv2
import time
import gc
import torch
from collections import deque
from ultralytics import YOLO

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32

class Yolo26DetectorNode(Node):
    def __init__(self):
        super().__init__('yolo26_detector')
        
        self.detection_pub = self.create_publisher(Int32MultiArray, '/detections', 10)
        self.metrics_pub = self.create_publisher(Float32, '/system_metrics', 10)
        
        self.get_logger().info("🚀 [실제 주행용 No-GUI / No-Key] YOLO26 시스템을 구동합니다. (종료: Ctrl+C)")

        self.current_model = YOLO("/home/jet2/Desktop/project/nINT8.engine", task="detect")
        self.model_mode = "Light (nINT8)"

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self.fps_history = deque(maxlen=15)
        self.last_switch_time = time.time()
        self.switch_cooldown = 3.0

        self.frame_count = 0
        self.last_log_time = time.time()
        self.timer = self.create_timer(0.005, self.process_loop)

    def process_loop(self):
        ret, frame = self.cap.read()
        if not ret: return
        
        self.frame_count += 1
        if self.frame_count % 2 != 0:
            return  # cv2.waitKey를 완전히 빼서 딜레이 최소화

        start_time = time.time()
        results = self.current_model.track(frame, persist=True, tracker="bytetrack.yaml", conf=0.15, verbose=False)
        latency = (time.time() - start_time) * 1000
        
        metrics_msg = Float32()
        metrics_msg.data = latency
        self.metrics_pub.publish(metrics_msg)
        
        raw_fps = 1000 / latency if latency > 0 else 0
        self.fps_history.append(raw_fps)
        avg_fps = sum(self.fps_history) / len(self.fps_history)

        current_time = time.time()
        if current_time - self.last_log_time > 2.0:
            self.get_logger().info(f"📊 [RUN] {self.model_mode} | {avg_fps:.1f} FPS")
            self.last_log_time = current_time
        
        if current_time - self.last_switch_time > self.switch_cooldown:
            if self.model_mode == "Light (nINT8)" and avg_fps >= 45.0:
                self.get_logger().info(f"🍏 [MODE UP] sINT8 전환 완료 ({avg_fps:.1f} FPS)")
                del self.current_model
                torch.cuda.empty_cache()
                gc.collect()
                self.current_model = YOLO("/home/jet2/Desktop/project/sINT8.engine", task="detect")
                self.model_mode = "Heavy (sINT8)"
                self.last_switch_time = current_time
                self.fps_history.clear()
                
            elif self.model_mode == "Heavy (sINT8)" and avg_fps < 28.0:
                self.get_logger().warn(f"⚠️ [MODE DOWN] nINT8 안전 대피 완료 ({avg_fps:.1f} FPS)")
                del self.current_model
                torch.cuda.empty_cache()
                gc.collect()
                self.current_model = YOLO("/home/jet2/Desktop/project/nINT8.engine", task="detect")
                self.model_mode = "Light (nINT8)"
                self.last_switch_time = current_time
                self.fps_history.clear()

        if results[0].boxes is not None and len(results[0].boxes) > 0:
            box = results[0].boxes[0]
            cls_id = int(box.cls[0].item())
            xywh = box.xywh[0].tolist()
            x_center = int(xywh[0])
            y_center = int(xywh[1])

            detection_msg = Int32MultiArray()
            detection_msg.data = [cls_id, x_center, y_center]
            self.detection_pub.publish(detection_msg)

    def destroy_node(self):
        self.get_logger().info("🔒 [안전 종료] 카메라 자원을 해제합니다.")
        self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Yolo26DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
