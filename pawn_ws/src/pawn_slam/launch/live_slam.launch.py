"""Live SLAM of one or more drones, and the global map.

    ros2 launch pawn_slam live_slam.launch.py                              # from a running PAWN GCS
    ros2 launch pawn_slam live_slam.launch.py session:=<folder> flight:=1  # from a recording, no drone
    ros2 launch pawn_slam live_slam.launch.py drone_id:=1,2                # two drones of the GCS
    ros2 launch pawn_slam live_slam.launch.py drone_id:=1,2 session:=<folder>,<folder> flight:=1,1
    options: url:=http://127.0.0.1:8080 gcs_drone:=tello1 tracker:=orbslam3 rviz:=true

Drone n runs under /drone_<n>. Which GCS drone that is (tello1, sim1 ...) the bridge asks the GCS, unless gcs_drone:=
names it; slam_node takes the calibration of that drone. With one drone its world is the frame ``world``. With
several, each has ``drone_<n>/world``, and global_map_node connects them to ``world`` once the drones have seen the
same place.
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

    ids, gcs, sessions, flights = values("drone_id"), values("gcs_drone"), values("session"), values("flight")
    if not ids:
        raise RuntimeError("drone_id:= is empty")
    if not all(i.isdigit() and int(i) >= 1 for i in ids):
        raise RuntimeError(f"drone_id:= takes numbers from 1 up, separated by commas, not {ids}")
    if gcs and len(gcs) != len(ids):
        raise RuntimeError("give one gcs_drone for each drone_id, separated by commas")
    if sessions and len(sessions) != len(ids) or flights and len(flights) != len(sessions):
        raise RuntimeError("give one session (and one flight) for each drone, separated by commas")
    namespaces = [f"drone_{i}" for i in ids]
    out = []
    for k, (i, ns) in enumerate(zip(ids, namespaces)):
        world = "world" if len(ids) == 1 else f"{ns}/world"
        out.append(Node(package="pawn_slam", executable="slam_node", name="slam_node", namespace=ns,
                        output="screen",
                        parameters=[{"drone_id": int(i), "gcs_drone": gcs[k] if gcs else "", "world": world,
                                     "tracker": LaunchConfiguration("tracker")}]))
        if sessions:
            out.append(Node(package="pawn_slam", executable="session_player", name="session_player", namespace=ns,
                            output="screen",
                            arguments=[sessions[k], "--drone-id", i] + (["--flight", flights[k]] if flights else [])))
        else:
            out.append(Node(package="pawn_slam", executable="gcs_bridge", name="slam_gcs_listener", namespace=ns,
                            output="screen",
                            parameters=[{"drone_id": int(i), "gcs_drone": gcs[k] if gcs else "",
                                         "url": LaunchConfiguration("url")}]))
    out.append(Node(package="pawn_slam", executable="global_map_node", output="screen",
                    parameters=[{"drones": namespaces}]))
    config = "offline_slam.rviz" if len(ids) == 1 else "two_drones.rviz"
    out.append(Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
                    arguments=["-d", PathJoinSubstitution([FindPackageShare("pawn_slam"), "rviz", config])]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drone_id", default_value="1", description="drone number(s): 1, or several: 1,2"),
        DeclareLaunchArgument("gcs_drone", default_value="",
                              description="GCS id(s) of the drone(s), e.g. tello1; empty: ask the GCS / the telemetry"),
        DeclareLaunchArgument("url", default_value="http://127.0.0.1:8080", description="address of the PAWN GCS"),
        DeclareLaunchArgument("session", default_value="", description="play this recording instead of the GCS"),
        DeclareLaunchArgument("flight", default_value="", description="with session: only this flight (1-based)"),
        DeclareLaunchArgument("tracker", default_value="orbslam3"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=nodes),
    ])
