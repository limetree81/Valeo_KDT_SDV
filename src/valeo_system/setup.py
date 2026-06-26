from glob import glob
from setuptools import setup

package_name = "valeo_system"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "pyyaml"],
    zip_safe=True,
    maintainer="kimsehyun",
    maintainer_email="tpgus996@gmail.com",
    description="Valeo autonomous system integration layer (central config + master launch + gap nodes).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "node_bundle = valeo_system.node_bundle:main",
            "stopline_cam_node = valeo_system.stopline_cam_node:main",
            "lane_fusion_node = valeo_system.lane_fusion_node:main",
            "edge_optimizer_node = valeo_system.edge_optimizer_node:main",
            "kpi_logger_node = valeo_system.kpi_logger_node:main",
            "rear_monitor_node = valeo_system.rear_monitor_node:main",
            "perception_adapter_node = valeo_system.perception_adapter_node:main",
            "odom_to_ego_node = valeo_system.odom_to_ego_node:main",
            "init_pose_node = valeo_system.init_pose_node:main",
            "stopline_prior_node = valeo_system.stopline_prior_node:main",
            "depth_prior_node = valeo_system.depth_prior_node:main",
            "landmark_udp_node = valeo_system.landmark_udp_node:main",
            "control_debug_node = valeo_system.control_debug_node:main",
        ],
    },
)
