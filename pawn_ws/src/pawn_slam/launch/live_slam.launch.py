"""Live SLAM of one drone.

    ros2 launch pawn_slam live_slam.launch.py                              # from a running PAWN GCS
    ros2 launch pawn_slam live_slam.launch.py session:=<folder> flight:=1  # from a recording, no drone
    options: drone:=tello1 url:=http://127.0.0.1:8080 tracker:=orbslam3 rviz:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def source(context):
    session, flight = (LaunchConfiguration(k).perform(context) for k in ("session", "flight"))
    if session:
        return [Node(package="pawn_slam", executable="session_player", output="screen",
                     arguments=[session] + (["--flight", flight] if flight else []))]
    return [Node(package="pawn_slam", executable="gcs_bridge", output="screen",
                 parameters=[{"drone": LaunchConfiguration("drone"), "url": LaunchConfiguration("url")}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drone", default_value="tello1"),
        DeclareLaunchArgument("url", default_value="http://127.0.0.1:8080", description="address of the PAWN GCS"),
        DeclareLaunchArgument("session", default_value="", description="play this recording instead of the GCS"),
        DeclareLaunchArgument("flight", default_value="", description="with session: only this flight (1-based)"),
        DeclareLaunchArgument("tracker", default_value="orbslam3"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="pawn_slam", executable="slam_node", output="screen",
             parameters=[{"drone": LaunchConfiguration("drone"), "tracker": LaunchConfiguration("tracker")}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([FindPackageShare("pawn_slam"), "rviz", "offline_slam.rviz"])]),
        OpaqueFunction(function=source),
    ])
