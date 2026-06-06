import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist
import math

class WaypointFollowerNode(Node):
    def __init__(self):
        super().__init__('waypoint_follower_node')
        
        self.gps_sub = self.create_subscription(NavSatFix, 'gps/fix', self.gps_callback, 10)
        self.heading_sub = self.create_subscription(Float64, 'heading', self.heading_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        self.current_lat = None
        self.current_lon = None
        self.current_heading = None
        
        # 🎯 임의의 목적지 (대구의 특정 좌표 예시)
        self.target_lat = 35.8545
        self.target_lon = 128.5660
        
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Waypoint Follower Node has been started!')

    def gps_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude

    def heading_callback(self, msg):
        self.current_heading = msg.data

    def control_loop(self):
        # 데이터가 모두 들어와야 연산 시작
        if None in [self.current_lat, self.current_lon, self.current_heading]:
            return
            
        # --- (하버사인 공식을 이용한 거리 및 방위각 계산) ---
        lat1, lon1 = math.radians(self.current_lat), math.radians(self.current_lon)
        lat2, lon2 = math.radians(self.target_lat), math.radians(self.target_lon)
        dlon, dlat = lon2 - lon1, lat2 - lat1
        
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        distance = 6371000.0 * (2 * math.atan2(math.sqrt(a), math.sqrt(1-a)))
        
        y = math.sin(dlon) * math.cos(lat2)
        x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
        target_bearing = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
        
        # --- (조향 오차 계산 및 제어 명령 생성) ---
        steering_error = target_bearing - self.current_heading
        if steering_error > 180.0: steering_error -= 360.0
        elif steering_error < -180.0: steering_error += 360.0
            
        twist_msg = Twist()
        
        if distance < 1.5:
            twist_msg.linear.x = 0.0; twist_msg.angular.z = 0.0
            self.get_logger().info('🎯 목적지 도착!')
        else:
            twist_msg.linear.x = 0.1 if abs(steering_error) > 45.0 else 0.3
            twist_msg.angular.z = max(min(steering_error * 0.02, 0.5), -0.5)
            
        self.cmd_pub.publish(twist_msg)
        self.get_logger().info(f'Dist: {distance:.1f}m | Error: {steering_error:.1f}° | Steer: {twist_msg.angular.z:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollowerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
