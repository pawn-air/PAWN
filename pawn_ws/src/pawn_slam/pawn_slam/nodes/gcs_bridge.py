"""ROS node: republishes one drone's video and telemetry from a running PAWN GCS. Listens only (live/gcs_client.py):
it has no subscriptions, no services and no way to send anything to the GCS or the drone.

    ros2 run pawn_slam gcs_bridge --ros-args -p drone_id:=1 -p url:=http://127.0.0.1:8080

Publishes under /drone_<drone_id>. Which GCS drone that is (tello1, sim1 ...) comes from ``gcs_drone``, or, left
empty, from the GCS's drone list (pick_drone): tello<n>, or sim<n> when the GCS runs its simulator.
"""
from __future__ import annotations

import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from ..live.gcs_client import GcsClient, fetch_status, pick_drone
from ..ros import msgs
from .common import image_topic, namespace, telemetry_msg, telemetry_topic


class GcsBridge(Node):
    def __init__(self, **kw) -> None:
        super().__init__("gcs_bridge", **kw)
        drone_id = int(self.declare_parameter("drone_id", 1).value)
        gcs_drone = str(self.declare_parameter("gcs_drone", "").value).strip()
        url = self.declare_parameter("url", "http://127.0.0.1:8080").value
        ns = namespace(drone_id)
        gcs_drone = gcs_drone or self._find(url, drone_id)
        self.get_logger().info(f"GCS drone {gcs_drone} -> /{ns}")
        self._frame = f"{ns}/camera_optical_frame"
        self._images = self.create_publisher(CompressedImage, image_topic(ns), 5)
        self._telemetry = self.create_publisher(String, telemetry_topic(ns), 50)
        self.client = GcsClient(
            url, gcs_drone, lambda t, m: self._telemetry.publish(telemetry_msg(m)),
            lambda t, jpeg: self._images.publish(msgs.compressed_image(t, self._frame, jpeg)),
            lambda text: self.get_logger().info(text)).start()

    def _find(self, url: str, drone_id: int, retry_s: float = 2.0) -> str:
        """Waits for the GCS and asks it which drone is number ``drone_id``."""
        said = None
        while True:
            try:
                found = pick_drone(fetch_status(url), drone_id)
                why = f"the GCS has no drone number {drone_id} yet"
            except (OSError, ValueError) as e:
                found, why = None, f"{type(e).__name__}: {e}"
            if found:
                return found
            if why != said:
                self.get_logger().info(f"{why}; asking {url} again every {retry_s:.0f} s")
                said = why
            time.sleep(retry_s)

    def destroy_node(self) -> None:
        if hasattr(self, "client"):
            self.client.stop()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = GcsBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # launch repeats the Ctrl+C: finish cleaning up
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
