from glob import glob

from setuptools import find_packages, setup

package_name = "pawn_slam"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Burkay Tunçtürk",
    maintainer_email="burkay.tuncturk@gmail.com",
    description="PAWN monocular SLAM for DJI Tello drones, run offboard on the ground station.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "calibrate_camera = pawn_slam.tools.calibrate_camera:main",
        "session_info = pawn_slam.offline.session:main",
        "telemetry_track = pawn_slam.offline.telemetry_track:main",
        "track = pawn_slam.offline.track:main",
        "evaluate = pawn_slam.offline.evaluate:main",
        "fuse = pawn_slam.offline.fuse:main",
        "merge = pawn_slam.offline.merge:main",
        "densify = pawn_slam.offline.densify:main",
        "gcs_bridge = pawn_slam.nodes.gcs_bridge:main",
        "session_player = pawn_slam.nodes.session_player:main",
        "slam_node = pawn_slam.nodes.slam_node:main",
        "global_map_node = pawn_slam.nodes.global_map_node:main",
    ]},
)
