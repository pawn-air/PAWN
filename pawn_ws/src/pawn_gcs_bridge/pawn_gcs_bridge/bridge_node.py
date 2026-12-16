"""ROS 2 node bridging pawn_gcs (FastAPI REST + WebSocket) to PAWN ROS 2 topics.

Published topics (relative, namespaced under /drone_<id> by launch):
  - camera/image_raw   (sensor_msgs/Image, bgr8)
  - imu/data_raw       (sensor_msgs/Imu)
  - gcs/battery        (std_msgs/Float32)
  - gcs/state_json     (std_msgs/String)

Subscribed topics (relative, namespaced under /drone_<id>):
  - autopilot/cmd_vel  (geometry_msgs/Twist)  -> mapped to Tello RC sticks [lr, fb, ud, yaw]
  - autopilot/command  (std_msgs/String)      -> discrete SDK commands (takeoff, land, hover, emergency)
"""

from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from typing import Any

import cv2
import numpy as np

from pawn_gcs_bridge.gcs_client import (
    PawnGcsHttpClient,
    resolve_drone_id,
    stream_control_ws,
    stream_video_ws,
)
from pawn_gcs_bridge.protocol import VideoPacket, tello_state_to_imu, twist_to_rc

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, Imu
    from std_msgs.msg import Float32, String

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False


class PawnGcsBridgeNode(Node if ROS2_AVAILABLE else object):
    """Bridges a single drone in pawn_gcs to its ROS 2 namespace."""

    def __init__(self) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError("ROS 2 (rclpy) is not installed in the current environment.")

        super().__init__("pawn_gcs_bridge_node")

        default_url = os.environ.get("PAWN_GCS_URL", "http://127.0.0.1:8080")
        self.declare_parameter("drone_id", 1)
        self.declare_parameter("gcs_url", default_url)
        self.declare_parameter("gcs_drone_id", "")
        self.declare_parameter("auto_connect", True)
        self.declare_parameter("max_speed_xy", 0.6)
        self.declare_parameter("max_speed_z", 0.4)
        self.declare_parameter("max_yaw_rate", 1.0)
        self.declare_parameter("stick_limit", 50)
        self.declare_parameter("cmd_timeout_sec", 0.5)

        self.drone_id = int(self.get_parameter("drone_id").value)
        self.gcs_url = str(self.get_parameter("gcs_url").value)
        self.gcs_drone_id = str(self.get_parameter("gcs_drone_id").value).strip()
        self.auto_connect = bool(self.get_parameter("auto_connect").value)
        self.max_speed_xy = float(self.get_parameter("max_speed_xy").value)
        self.max_speed_z = float(self.get_parameter("max_speed_z").value)
        self.max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        self.stick_limit = int(self.get_parameter("stick_limit").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)

        self.camera_frame = f"drone_{self.drone_id}/camera_optical_frame"
        self.base_frame = f"drone_{self.drone_id}/base_link"
        self.client = PawnGcsHttpClient(self.gcs_url)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_image = self.create_publisher(Image, "camera/image_raw", sensor_qos)
        self.pub_imu = self.create_publisher(Imu, "imu/data_raw", sensor_qos)
        self.pub_battery = self.create_publisher(Float32, "gcs/battery", 10)
        self.pub_state_json = self.create_publisher(String, "gcs/state_json", 10)

        self.sub_cmd_vel = self.create_subscription(
            Twist, "autopilot/cmd_vel", self._on_cmd_vel, 10
        )
        self.sub_command = self.create_subscription(
            String, "autopilot/command", self._on_command, 10
        )

        self._lock = threading.Lock()
        self._latest_sticks: list[int] | None = None
        self._latest_sticks_time: float = 0.0
        self._stop_event = threading.Event()

        self.get_logger().info(
            f"[PAWN BRIDGE] drone_id={self.drone_id} ({self.gcs_drone_id or 'auto'}) <-> {self.gcs_url}"
        )

        self._worker = threading.Thread(target=self._run_async_loops, daemon=True)
        self._worker.start()

    def _on_cmd_vel(self, msg: Twist) -> None:
        sticks = twist_to_rc(
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.z,
            max_speed_xy=self.max_speed_xy,
            max_speed_z=self.max_speed_z,
            max_yaw_rate=self.max_yaw_rate,
            stick_limit=self.stick_limit,
        )
        with self._lock:
            self._latest_sticks = sticks
            self._latest_sticks_time = time.monotonic()

    def _on_command(self, msg: String) -> None:
        text = msg.data.strip()
        if not text or not self.gcs_drone_id:
            return
        try:
            if text.lower() == "hover":
                with self._lock:
                    self._latest_sticks = [0, 0, 0, 0]
                    self._latest_sticks_time = time.monotonic()
                self.client.hover(self.gcs_drone_id)
            elif text.lower() == "emergency":
                with self._lock:
                    self._latest_sticks = None
                self.client.emergency(self.gcs_drone_id)
            else:
                self.client.send_command(self.gcs_drone_id, text)
        except Exception as exc:
            self.get_logger().warn(f"[PAWN BRIDGE] command '{text}' failed: {exc}")

    def _get_active_sticks(self) -> list[int] | None:
        with self._lock:
            if self._latest_sticks is None:
                return None
            if (time.monotonic() - self._latest_sticks_time) > self.cmd_timeout_sec:
                return None
            return list(self._latest_sticks)

    def _publish_video_packet(self, packet: VideoPacket) -> None:
        buf = np.frombuffer(packet.jpeg_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None:
            return

        msg = Image()
        msg.header.stamp.sec = packet.stamp_sec
        msg.header.stamp.nanosec = packet.stamp_nanosec
        msg.header.frame_id = self.camera_frame
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(bgr.shape[1] * 3)
        msg.data = bgr.tobytes()
        self.pub_image.publish(msg)

    def _publish_telemetry(self, payload: dict[str, Any]) -> None:
        state = payload.get("state")
        if not isinstance(state, dict):
            return
        sample = tello_state_to_imu(state)

        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = self.base_frame
        imu_msg.orientation.x = sample.qx
        imu_msg.orientation.y = sample.qy
        imu_msg.orientation.z = sample.qz
        imu_msg.orientation.w = sample.qw
        imu_msg.linear_acceleration.x = sample.ax
        imu_msg.linear_acceleration.y = sample.ay
        imu_msg.linear_acceleration.z = sample.az
        self.pub_imu.publish(imu_msg)

        if sample.battery_pct >= 0.0:
            bat_msg = Float32()
            bat_msg.data = float(sample.battery_pct)
            self.pub_battery.publish(bat_msg)

        raw_msg = String()
        raw_msg.data = json.dumps(payload)
        self.pub_state_json.publish(raw_msg)

    def _run_async_loops(self) -> None:
        asyncio.run(self._async_supervisor())

    async def _async_supervisor(self) -> None:
        stop_fn = self._stop_event.is_set

        while not self.gcs_drone_id and not stop_fn():
            try:
                status = await asyncio.to_thread(self.client.get_status)
                resolved = resolve_drone_id(status, self.drone_id)
                if resolved:
                    self.gcs_drone_id = resolved
                    self.get_logger().info(
                        f"[PAWN BRIDGE] Resolved drone_id={self.drone_id} -> '{self.gcs_drone_id}'"
                    )
                    break
            except Exception as exc:
                self.get_logger().warn(f"[PAWN BRIDGE] waiting for GCS /api/status: {exc}")
            await asyncio.sleep(0.5)

        if stop_fn() or not self.gcs_drone_id:
            return

        async def auto_connect_loop() -> None:
            if not self.auto_connect:
                return
            while not stop_fn():
                try:
                    resp = await asyncio.to_thread(self.client.connect_drone, self.gcs_drone_id)
                    if resp.get("ok", True):
                        self.get_logger().info(
                            f"[PAWN BRIDGE] auto_connect succeeded for {self.gcs_drone_id}"
                        )
                        return
                except Exception as exc:
                    self.get_logger().warn(f"[PAWN BRIDGE] auto_connect retrying: {exc}")
                await asyncio.sleep(1.0)

        async def video_loop() -> None:
            while not stop_fn():
                try:
                    await stream_video_ws(
                        self.client, self.gcs_drone_id, self._publish_video_packet, stop_fn
                    )
                except Exception as exc:
                    self.get_logger().warn(f"[PAWN BRIDGE] video WS reconnecting: {exc}")
                    await asyncio.sleep(1.0)

        async def control_loop() -> None:
            while not stop_fn():
                try:
                    await stream_control_ws(
                        self.client,
                        self.gcs_drone_id,
                        self._publish_telemetry,
                        self._get_active_sticks,
                        stop_fn,
                    )
                except Exception as exc:
                    self.get_logger().warn(f"[PAWN BRIDGE] control WS reconnecting: {exc}")
                    await asyncio.sleep(1.0)

        await asyncio.gather(auto_connect_loop(), video_loop(), control_loop())

    def destroy_node(self) -> bool:
        self._stop_event.set()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PawnGcsBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
