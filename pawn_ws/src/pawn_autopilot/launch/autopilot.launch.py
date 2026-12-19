"""Launch file for pawn_autopilot (compatible with pawn_bringup & compose.autopilot.yaml)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    drone_id = int(LaunchConfiguration("drone_id").perform(context))
    pose_topic = LaunchConfiguration("pose_topic").perform(context)
    low_battery_rth_pct = float(LaunchConfiguration("low_battery_rth_pct").perform(context))

    return [
        Node(
            package="pawn_autopilot",
            executable="autopilot_node",
            name="pawn_autopilot_node",
            namespace=f"drone_{drone_id}",
            output="screen",
            parameters=[
                {
                    "drone_id": drone_id,
                    "pose_topic": pose_topic,
                    "low_battery_rth_pct": low_battery_rth_pct,
                }
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("drone_id", default_value="1"),
            DeclareLaunchArgument("pose_topic", default_value="map/scaled_pose"),
            DeclareLaunchArgument("low_battery_rth_pct", default_value="20.0"),
            OpaqueFunction(function=_build_nodes),
        ]
    )
