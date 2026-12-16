from glob import glob
import os
from setuptools import find_packages, setup

package_name = "pawn_autopilot"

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
    description="Autonomous exploration, path planning, and RTH for PAWN",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "autopilot_node = pawn_autopilot.autopilot_node:main",
        ],
    },
)
