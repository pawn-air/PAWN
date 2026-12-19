"""ROS node: republishes one drone's video and telemetry from a running PAWN GCS. Listens only (live/gcs_client.py):
it has no subscriptions, no services and no way to send anything to the GCS or the drone.

    ros2 run pawn_slam gcs_bridge --ros-args -p drone:=tello1 -p url:=http://127.0.0.1:8080
"""
from __future__ import annotations

import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from ..live.gcs_client import GcsClient
from ..ros import msgs
from .common import image_topic, telemetry_msg, telemetry_topic


class GcsBridge(Node):
    def __init__(self, **kw) -> None:
        super().__init__("gcs_bridge", **kw)
        ns = self.declare_parameter("drone", "tello1").value
        url = self.declare_parameter("url", "http://127.0.0.1:8080").value
        self._frame = f"{ns}/camera_optical_frame"
        self._images = self.create_publisher(CompressedImage, image_topic(ns), 5)
        self._telemetry = self.create_publisher(String, telemetry_topic(ns), 50)
        self.client = GcsClient(
            url, ns, lambda t, m: self._telemetry.publish(telemetry_msg(m)),
            lambda t, jpeg: self._images.publish(msgs.compressed_image(t, self._frame, jpeg)),
            lambda text: self.get_logger().info(text)).start()

    def destroy_node(self) -> None:
        self.client.stop()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GcsBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # launch repeats the Ctrl+C: finish cleaning up
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
