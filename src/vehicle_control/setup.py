# WIP / stub - SIL only, not hardware-verified, pending review
from glob import glob
from setuptools import setup

package_name = "vehicle_control"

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
    description="Pure Pursuit path-tracking controller (SIL stub).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "pure_pursuit_node = vehicle_control.pure_pursuit_node:main",
            "sil_vehicle_sim = vehicle_control.sil_vehicle_sim:main",
        ],
    },
)
