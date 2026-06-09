# WIP / stub - SIL only, not hardware-verified, pending review
from glob import glob
from setuptools import setup

package_name = "lidar_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="kimsehyun",
    maintainer_email="tpgus996@gmail.com",
    description="LiDAR perception: DBSCAN clusterer + log-odds occupancy grid (SIL stub, perception-team owned).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lidar_clusterer_node = lidar_perception.lidar_clusterer_node:main",
            "occupancy_grid_node = lidar_perception.occupancy_grid_node:main",
        ],
    },
)
