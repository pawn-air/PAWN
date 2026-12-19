"""Start the PAWN stack or the ROS nodes hosted by one Compose service."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _default_orb_slam3_dir() -> str:
    env_dir = os.environ.get("ORB_SLAM3_DIR", "").strip()
    if env_dir:
        return env_dir
    for candidate in ("~/ORB_SLAM3", "~/PAWN/ORB_SLAM3"):
        expanded = os.path.expanduser(candidate)
        if os.path.isdir(expanded):
            return expanded
    return os.path.expanduser("~/ORB_SLAM3")


def include_launch(package, filename, arguments):
    launch_file = Path(get_package_share_directory(package)) / "launch" / filename
    if not launch_file.is_file():
        raise FileNotFoundError(f"{package} launch file not found: {launch_file}")
    return GroupAction([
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
    camera_source = value("camera_source")
    namespace_args = {"drone_id": str(drone_id)}
    actions = []

    enable_bridge = value("enable_bridge")
    run_bridge = role == "bridge" or (
        role == "all" and (enable_bridge == "true" or (enable_bridge == "auto" and camera_source == "external"))
    )
    if run_bridge:
        bridge_package = value("bridge_package")
        bridge_launch = value("bridge_launch")
        if not bridge_package or not bridge_launch:
            raise ValueError("The GCS bridge requires bridge_package and bridge_launch.")
        bridge_args = {**namespace_args, "gcs_url": value("gcs_url")}
        actions.append(include_launch(bridge_package, bridge_launch, bridge_args))

    if role in ("all", "ros-core") and value("enable_slam") == "true":
        settings_path = value("settings_path")
        if camera_source == "external" and not settings_path:
            settings_path = str(
                Path(get_package_share_directory("pawn_bringup")) / "config" / "tello_960x720.yaml"
            )
        slam_args = {
            **namespace_args,
            "settings_path": settings_path,
            "enable_mapping": value("enable_mapping"),
            "orb_slam3_dir": value("orb_slam3_dir"),
        }
        if camera_source == "external":
            slam_launch = "slam_node.launch.py"
        else:
            slam_launch = "slam_demo.launch.py"
            slam_args.update(
                camera_source=camera_source,
                dataset_path=value("dataset_path"),
                video_path=value("video_path"),
                rviz=value("rviz"),
            )
        actions.append(include_launch("pawn_orbslam3", slam_launch, slam_args))

    if role == "vision" or (role == "all" and value("enable_vision") == "true"):
        actions.append(include_launch("pawn_vision", "pawn_vision.launch.py", namespace_args))

    if role == "autopilot" or (role == "all" and value("enable_autopilot") == "true"):
        autopilot_launch = value("autopilot_launch")
        if not autopilot_launch:
            raise ValueError("The autopilot requires autopilot_launch.")
        actions.append(include_launch("pawn_autopilot", autopilot_launch, namespace_args))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "role", default_value="all", choices=["all", "ros-core", "vision", "bridge", "autopilot"]
        ),
        DeclareLaunchArgument("drone_id", default_value="1", description="Drone number used for the ROS namespace"),
        DeclareLaunchArgument(
            "camera_source", default_value="external", choices=["external", "euroc", "video"]
        ),
        DeclareLaunchArgument("dataset_path", default_value="", description="EuRoC sequence directory"),
        DeclareLaunchArgument("video_path", default_value="", description="Recorded video file"),
        DeclareLaunchArgument(
            "settings_path",
            default_value="",
            description="Camera calibration YAML (defaults to tello_960x720.yaml when camera_source=external)",
        ),
        DeclareLaunchArgument(
            "orb_slam3_dir",
            default_value=_default_orb_slam3_dir(),
            description="Path to patched ORB_SLAM3 root directory",
        ),
        DeclareLaunchArgument(
            "gcs_url",
            default_value=os.environ.get("PAWN_GCS_URL", "http://127.0.0.1:8080"),
            description="PAWN GCS HTTP/WebSocket base URL",
        ),
        DeclareLaunchArgument("enable_bridge", default_value="auto", choices=["auto", "true", "false"]),
        DeclareLaunchArgument("enable_slam", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_mapping", default_value="true", choices=["true", "false"]),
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
