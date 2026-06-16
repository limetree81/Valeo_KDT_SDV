#!/usr/bin/env python3
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        
        # 📡 /image_raw 토픽을 발행할 퍼블리셔 정의 (아키텍처 규격 반영)
        self.image_pub = self.create_publisher(Image, '/image_raw', 10)
        self.bridge = CvBridge()
        
        # 📷 카메라 및 해상도 세팅
        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        if not self.cap.isOpened():
            self.get_logger().error("❌ 전방 카메라(포트 0번)를 열 수 없습니다!")
            return

        self.get_logger().info("🚀 [카메라 전담 노드] v4l2 장치를 활성화하고 /image_raw 토픽 발행을 시작합니다.")
        
        # ⏱️ 30 FPS 주기로 이미지를 뿜어내기 위한 타이머 세팅 (약 0.033초 주기)
        self.timer = self.create_timer(0.033, self.publish_frame)

    def publish_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        try:
            # OpenCV 행렬(BGR8) 데이터를 ROS2 이미지 메시지 통신 규격으로 포장
            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = "camera_link"
            
            # 토픽 발행!
            self.image_pub.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"❌ 이미지 토픽 변환 및 발행 실패: {e}")

    def destroy_node(self):
        self.get_logger().info("🔒 카메라 자원을 반납하고 드라이버를 닫습니다.")
        self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
