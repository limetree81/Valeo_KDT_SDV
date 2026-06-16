from glob import glob
from setuptools import setup

package_name = "valeo_can_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/dbc", glob("dbc/*.dbc")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="valeo",
    maintainer_email="user@example.com",
    description="CAN bridge and wheel odometry node for the Valeo autonomous car project.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "can_bridge_node = valeo_can_bridge.can_bridge_node:main",
            "can_uplink_node = valeo_can_bridge.can_uplink_node:main",
            "ui_command_node = valeo_can_bridge.ui_command_node:main",
            "jetson_telemetry_node = valeo_can_bridge.jetson_telemetry_node:main",
            "behavior_fsm_node = valeo_can_bridge.behavior_fsm_node:main",
            "datum_node = valeo_can_bridge.datum_node:main",
            "obstacle_reaction_node = valeo_can_bridge.obstacle_reaction_node:main",
        ],
    },
)
