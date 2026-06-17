import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64

class SensorMonitorNode(Node):
    def __init__(self):
        super().__init__('sensor_monitor_node')
        
        # GPS와 나침반 데이터를 둘 다 구독(Subscribe)
        self.gps_sub = self.create_subscription(NavSatFix, 'gps/fix', self.gps_callback, 10)
        self.heading_sub = self.create_subscription(Float64, 'heading', self.heading_callback, 10)
        
        # 데이터 저장용 변수 초기화
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_heading = 0.0
        
        # 0.5초마다 화면에 출력하는 타이머
        self.timer = self.create_timer(0.5, self.print_status)
        self.get_logger().info('✅ 통합 센서 모니터링을 시작합니다...')

    def gps_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude

    def heading_callback(self, msg):
        self.current_heading = msg.data

    def print_status(self):
        # GPS와 각도 데이터가 둘 다 들어왔을 때만 출력
        if self.current_lat != 0.0 and self.current_heading != 0.0:
            self.get_logger().info(
                f'📍 위도: {self.current_lat:.6f} | '
                f'📍 경도: {self.current_lon:.6f} | '
                f'🧭 방향: {self.current_heading:.0f}°'
            )

def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
