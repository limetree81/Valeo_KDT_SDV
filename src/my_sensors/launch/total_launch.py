from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. 지자기 센서 (수다쟁이 끄기)
        Node(package='my_sensors', executable='compass_node', name='compass_node', output='log'),
        
        # 2. 방위각 계산 (수다쟁이 끄기)
        Node(package='my_sensors', executable='heading_node', name='heading_node', output='log'),

        # 3. 진짜 GPS 노드 (수다쟁이 끄기)
        Node(package='my_sensors', executable='ubx_gps_node', name='ubx_gps_node', output='log'),

        # 4. 모니터 노드 (★오직 얘만 화면에 3대장 출력★)
        Node(package='my_sensors', executable='monitor_node', name='monitor_node', output='screen')
    ])
