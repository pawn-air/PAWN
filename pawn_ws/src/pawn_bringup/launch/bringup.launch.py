"""Start the PAWN stack or the ROS nodes hosted by one Compose service.

SLAM is pawn_slam's live_slam.launch.py: under /drone_<id> it listens to the GCS (or plays a GCS recording with
session:=<folder>) and publishes slam/pose (metres, frame world) and /global_map/pointcloud. The autopilot and the GCS
bridge take that pose (slam/pose) as their map pose.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

# The map pose of the stack: pawn_slam's metric pose, relative to the drone's namespace.
SLAM_POSE = "slam/pose"


def include_launch(package, filename, arguments, remaps=()):
    launch_file = Path(get_package_share_directory(package)) / "launch" / filename
    if not launch_file.is_file():
        raise FileNotFoundError(f"{package} launch file not found: {launch_file}")
    return GroupAction([
        *(SetRemap(src=a, dst=b) for a, b in remaps),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(launch_file),
            launch_arguments=arguments.items(),
        )
    ])


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    role = value("role")
    drone_id = int(value("drone_id"))
    if drone_id < 1:
        raise ValueError("drone_id must be a positive integer")
    session = value("session")
    namespace_args = {"drone_id": str(drone_id)}
    actions = []

    enable_bridge = value("enable_bridge")
    run_bridge = role == "bridge" or (
        role == "all" and (enable_bridge == "true" or (enable_bridge == "auto" and not session))
    )
    if run_bridge:
        bridge_package = value("bridge_package")
        bridge_launch = value("bridge_launch")
        if not bridge_package or not bridge_launch:
            raise ValueError("The GCS bridge requires bridge_package and bridge_launch.")
        bridge_args = {**namespace_args, "gcs_url": value("gcs_url")}
        # the bridge shows map/scaled_pose in the GCS: that is the SLAM pose now
        actions.append(include_launch(bridge_package, bridge_launch, bridge_args,
                                      remaps=[("map/scaled_pose", SLAM_POSE)]))

    if role in ("all", "ros-core") and value("enable_slam") == "true":
        slam_args = {
            **namespace_args,
            "gcs_drone": value("gcs_drone"),
            "url": value("gcs_url"),
            "session": session,
            "flight": value("flight"),
            "rviz": value("rviz"),
        }
        actions.append(include_launch("pawn_slam", "live_slam.launch.py", slam_args))

    if role == "vision" or (role == "all" and value("enable_vision") == "true"):
        actions.append(include_launch("pawn_vision", "pawn_vision.launch.py", namespace_args))

    if role == "autopilot" or (role == "all" and value("enable_autopilot") == "true"):
        autopilot_launch = value("autopilot_launch")
        if not autopilot_launch:
            raise ValueError("The autopilot requires autopilot_launch.")
        actions.append(include_launch("pawn_autopilot", autopilot_launch, {**namespace_args, "pose_topic": SLAM_POSE}))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "role", default_value="all", choices=["all", "ros-core", "vision", "bridge", "autopilot"]
        ),
        DeclareLaunchArgument("drone_id", default_value="1", description="Drone number used for the ROS namespace"),
        DeclareLaunchArgument(
            "gcs_drone",
            default_value="",
            description="GCS id of the drone for SLAM (e.g. tello1); empty: ask the GCS (tello<id>, or sim<id>)",
        ),
        DeclareLaunchArgument(
            "session",
            default_value="",
            description="SLAM from this GCS recording folder instead of the live GCS (no bridge in auto mode)",
        ),
        DeclareLaunchArgument("flight", default_value="", description="with session: only this flight (1-based)"),
        DeclareLaunchArgument(
            "gcs_url",
            default_value=os.environ.get("PAWN_GCS_URL", "http://127.0.0.1:8080"),
            description="PAWN GCS HTTP/WebSocket base URL",
        ),
        DeclareLaunchArgument("enable_bridge", default_value="auto", choices=["auto", "true", "false"]),
        DeclareLaunchArgument("enable_slam", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_vision", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument(
            "enable_autopilot",
            default_value="false",
            choices=["true", "false"],
            description="Enable pawn_autopilot when role=all (disabled by default while WIP)",
        ),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "bridge_package", default_value="pawn_gcs_bridge", description="ROS package providing the GCS bridge"
        ),
        DeclareLaunchArgument(
            "bridge_launch",
            default_value="gcs_bridge.launch.py",
            description="Installed GCS bridge launch accepting drone_id",
        ),
        DeclareLaunchArgument(
            "autopilot_launch",
            default_value="autopilot.launch.py",
            description="Installed autopilot launch accepting drone_id",
        ),
        OpaqueFunction(function=start),
    ])
