import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
import smbus2
import time

class CompassNode(Node):
    def __init__(self):
        super().__init__('compass_node')
        self.publisher_ = self.create_publisher(MagneticField, 'mag_data', 10)
        timer_period = 0.1  # 10Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # I2C 세팅
        self.bus = smbus2.SMBus(7)
        self.address = 0x0D
        self.bus.write_byte_data(self.address, 0x09, 0x1D)
        self.get_logger().info('Compass Node has been started!')

    def timer_callback(self):
        data = self.bus.read_i2c_block_data(self.address, 0x00, 6)
        x = (data[1] << 8 | data[0])
        y = (data[3] << 8 | data[2])
        z = (data[5] << 8 | data[4])
        
        # 16비트 음수 처리
        x = x - 65536 if x > 32767 else x
        y = y - 65536 if y > 32767 else y
        z = z - 65536 if z > 32767 else z

        # ROS 메시지 포장
        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.magnetic_field.x = float(x)
        msg.magnetic_field.y = float(y)
        msg.magnetic_field.z = float(z)
        
        self.publisher_.publish(msg)
        # self.get_logger().info(f'Publishing: X:{x}, Y:{y}, Z:{z}')

def main(args=None):
    rclpy.init(args=args)
    compass_node = CompassNode()
    rclpy.spin(compass_node)
    compass_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
