from setuptools import find_packages, setup

package_name = 'yolo_tracking'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jet2',
    maintainer_email='',
    description='',
    license='',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = yolo_tracking.camera_node:main',
	    'yolo_bench_test = yolo_tracking.yolo_bench_test:main',
            'yolo26_detector = yolo_tracking.yolo26_detector:main',
            'yolo26_detector_test = yolo_tracking.yolo26_detector_test:main',
        ],
    },
)
