"""Live SLAM of one or more drones, and the global map.

    ros2 launch pawn_slam live_slam.launch.py                              # from a running PAWN GCS
    ros2 launch pawn_slam live_slam.launch.py session:=<folder> flight:=1  # from a recording, no drone
    ros2 launch pawn_slam live_slam.launch.py drone:=tello1,tello2         # two drones of the GCS
    ros2 launch pawn_slam live_slam.launch.py drone:=tello1,tello2 session:=<folder>,<folder> flight:=1,1
    options: url:=http://127.0.0.1:8080 tracker:=orbslam3 rviz:=true

With one drone its world is the frame ``world``. With several, each has ``<drone>/world``, and global_map_node connects
them to ``world`` once the drones have seen the same place.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    def values(name):
        return [v.strip() for v in LaunchConfiguration(name).perform(context).split(",") if v.strip()]

    drones, sessions, flights = values("drone"), values("session"), values("flight")
    if not drones:
        raise RuntimeError("drone:= is empty")
    if sessions and len(sessions) != len(drones) or flights and len(flights) != len(sessions):
        raise RuntimeError("give one session (and one flight) for each drone, separated by commas")
    out = []
    for i, d in enumerate(drones):
        world = "world" if len(drones) == 1 else f"{d}/world"
        out.append(Node(package="pawn_slam", executable="slam_node", name=f"slam_node_{d}", output="screen",
                        parameters=[{"drone": d, "world": world, "tracker": LaunchConfiguration("tracker")}]))
        if sessions:
            out.append(Node(package="pawn_slam", executable="session_player", name=f"session_player_{d}",
                            output="screen",
                            arguments=[sessions[i], "--drone", d] + (["--flight", flights[i]] if flights else [])))
        else:
            out.append(Node(package="pawn_slam", executable="gcs_bridge", name=f"gcs_bridge_{d}", output="screen",
                            parameters=[{"drone": d, "url": LaunchConfiguration("url")}]))
    out.append(Node(package="pawn_slam", executable="global_map_node", output="screen",
                    parameters=[{"drones": drones}]))
    config = "offline_slam.rviz" if len(drones) == 1 else "two_drones.rviz"
    out.append(Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
                    arguments=["-d", PathJoinSubstitution([FindPackageShare("pawn_slam"), "rviz", config])]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drone", default_value="tello1", description="GCS drone id, or several: a,b"),
        DeclareLaunchArgument("url", default_value="http://127.0.0.1:8080", description="address of the PAWN GCS"),
        DeclareLaunchArgument("session", default_value="", description="play this recording instead of the GCS"),
        DeclareLaunchArgument("flight", default_value="", description="with session: only this flight (1-based)"),
        DeclareLaunchArgument("tracker", default_value="orbslam3"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=nodes),
    ])
