from setuptools import setup
import os
from glob import glob

package_name = 'my_sensors'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jet2',
    maintainer_email='jet2@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'compass_node = my_sensors.compass_node:main',
            'heading_node = my_sensors.heading_node:main',
            'waypoint_node = my_sensors.waypoint_follower_node:main',
            'monitor_node = my_sensors.sensor_monitor_node:main',
            'ubx_gps_node = my_sensors.ubx_gps_node:main'  # <== 진짜 GPS 노드 등록
        ],
    },
)
