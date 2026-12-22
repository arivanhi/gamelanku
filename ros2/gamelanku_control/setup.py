from glob import glob
import os
from setuptools import find_packages, setup

package_name = "gamelanku_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gamelanku",
    maintainer_email="gamelanku@example.com",
    description="ROS 2 Jazzy 8-DOF control node for Gamelanku robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "gamelanku_hardware_node = gamelanku_control.hardware_node:main",
        ],
    },
)
