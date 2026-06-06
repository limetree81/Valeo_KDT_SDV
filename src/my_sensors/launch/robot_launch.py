from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_sensors',
            executable='compass_node',
            name='compass_node',
            output='screen'
        ),
        Node(
            package='my_sensors',
            executable='heading_node',
            name='heading_node',
            output='screen'
        )
    ])
