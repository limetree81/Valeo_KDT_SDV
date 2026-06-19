# ⚠️ DEPRECATED — 권위 런치 아님. 정본은 valeo_system/launch/system.launch.py.
# 이 런치는 고아 can_odom_bridge + 자체 EKF를 띄운다. system.launch.py와 동시
# 실행하면 /wheel/odom·/imu/data 이중 발행으로 EKF 입력이 오염된다. 단독
# 센서 브링업 검증 용도로만 쓰고, 전체 시스템 기동에는 쓰지 말 것.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    can_channel = LaunchConfiguration('can_channel')
    gps_port = LaunchConfiguration('gps_port')
    gps_baud = LaunchConfiguration('gps_baud')

    ekf_local_config = PathJoinSubstitution([
        FindPackageShare('valeo_odom_bridge'),
        'config',
        'ekf_local.yaml',
    ])
    ekf_global_config = PathJoinSubstitution([
        FindPackageShare('valeo_odom_bridge'),
        'config',
        'ekf_global.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('can_channel', default_value='can1'),
        DeclareLaunchArgument('gps_port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'),
        DeclareLaunchArgument('gps_baud', default_value='115200'),

        Node(
            package='valeo_odom_bridge',
            executable='can_odom_bridge',
            name='can_odom_bridge',
            output='screen',
            parameters=[{'can_channel': can_channel}],
        ),
        Node(
            package='valeo_odom_bridge',
            executable='ubx_fix_bridge',
            name='ubx_fix_bridge',
            output='screen',
            parameters=[{'port': gps_port, 'baud': gps_baud}],
        ),
        Node(
            package='valeo_odom_bridge',
            executable='gps_enu_bridge',
            name='gps_enu_bridge',
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_imu_link',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_local_config],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_global_node',
            output='screen',
            parameters=[ekf_global_config],
            remappings=[('odometry/filtered', '/odometry/global')],
        ),
    ])
