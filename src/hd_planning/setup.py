# WIP / stub - SIL only, not hardware-verified, pending review
from glob import glob
from setuptools import setup

package_name = "hd_planning"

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
    description="HD map (ENU) lane centerline reference path planner (Tier 3, SIL stub).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "hd_path_node = hd_planning.hd_path_node:main",
            "hd_map_viz = hd_planning.hd_map_viz_node:main",
        ],
    },
)
