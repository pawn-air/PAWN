"""Launch file for pawn_gcs_bridge (compatible with pawn_bringup & compose.bridge.yaml)."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    drone_id = int(LaunchConfiguration("drone_id").perform(context))
    gcs_url = LaunchConfiguration("gcs_url").perform(context)
    gcs_drone_id = LaunchConfiguration("gcs_drone_id").perform(context)
    auto_connect = LaunchConfiguration("auto_connect").perform(context).lower() == "true"

    return [
        Node(
            package="pawn_gcs_bridge",
            executable="gcs_bridge_node",
            name="pawn_gcs_bridge_node",
            namespace=f"drone_{drone_id}",
            output="screen",
            parameters=[
                {
                    "drone_id": drone_id,
                    "gcs_url": gcs_url,
                    "gcs_drone_id": gcs_drone_id,
                    "auto_connect": auto_connect,
                }
            ],
        )
    ]


def generate_launch_description():
    default_url = os.environ.get("PAWN_GCS_URL", "http://127.0.0.1:8080")
    return LaunchDescription(
        [
            DeclareLaunchArgument("drone_id", default_value="1"),
            DeclareLaunchArgument("gcs_url", default_value=default_url),
            DeclareLaunchArgument("gcs_drone_id", default_value=""),
            # off: only a human presses Connect in the GCS; true = the bridge presses it (and retries)
            DeclareLaunchArgument("auto_connect", default_value="false"),
            OpaqueFunction(function=_build_nodes),
        ]
    )
