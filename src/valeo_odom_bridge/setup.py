from glob import glob

from setuptools import find_packages, setup

package_name = 'valeo_odom_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jet2',
    maintainer_email='tpgus996@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'can_odom_bridge = valeo_odom_bridge.can_odom_bridge:main',
            'ubx_fix_bridge = valeo_odom_bridge.ubx_fix_bridge:main',
            'gps_enu_bridge = valeo_odom_bridge.gps_enu_bridge:main',
            'compass_node = valeo_odom_bridge.compass_node:main',
        ],
    },
)
