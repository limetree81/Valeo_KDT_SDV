import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
from std_msgs.msg import Float64
import math

class HeadingCalculatorNode(Node):
    def __init__(self):
        super().__init__('heading_calculator_node')
        self.subscription = self.create_subscription(
            MagneticField,
            'mag_data',
            self.mag_callback,
            10
        )
        self.publisher_ = self.create_publisher(Float64, 'heading', 10)
        self.get_logger().info('Heading Calculator Node has been started!')

    def mag_callback(self, msg):
        # 1. X, Y, Z 데이터 모두 추출
        x = msg.magnetic_field.x
        y = msg.magnetic_field.y
        z = msg.magnetic_field.z
        
        # 2. 방위각 계산 (라디안 -> 도)
        heading_rad = math.atan2(y, x)
        heading_deg = math.degrees(heading_rad)
        
        if heading_deg < 0:
            heading_deg += 360.0

        out_msg = Float64()
        out_msg.data = heading_deg
        self.publisher_.publish(out_msg)
        
        # 3. 화면에 각도와 X, Y, Z 값을 한 줄로 예쁘게 출력!
        self.get_logger().info(f'Angle: {heading_deg:3.0f}° | X: {x:6.0f}, Y: {y:6.0f}, Z: {z:6.0f}')

def main(args=None):
    rclpy.init(args=args)
    node = HeadingCalculatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
