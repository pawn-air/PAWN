from glob import glob
import os
from setuptools import find_packages, setup

package_name = "pawn_gcs_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="PAWN Team",
    maintainer_email="heysem.kiziloglu@ug.bilkent.edu.tr",
    description="ROS 2 bridge for PAWN Ground Control Station (pawn_gcs)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gcs_bridge_node = pawn_gcs_bridge.bridge_node:main",
        ],
    },
)
