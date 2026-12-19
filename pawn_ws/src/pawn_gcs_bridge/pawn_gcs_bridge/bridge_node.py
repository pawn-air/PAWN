"""ROS 2 node bridging pawn_gcs (FastAPI REST + WebSocket) to PAWN ROS 2 topics.

Published topics (relative, namespaced under /drone_<id> by launch):
  - camera/image_raw   (sensor_msgs/Image, bgr8)
  - imu/data_raw       (sensor_msgs/Imu)
  - gcs/battery        (std_msgs/Float32)
  - gcs/state_json     (std_msgs/String)

Subscribes (relative, namespaced under /drone_<id>):
  - autopilot/cmd_vel               (geometry_msgs/Twist)      -> mapped to Tello RC sticks [lr, fb, ud, yaw]
  - autopilot/command               (std_msgs/String)          -> discrete SDK commands (takeoff, land, hover, emergency)
  - vision/hud_annotated            (sensor_msgs/Image)        -> pushed to GCS Vision HUD
  - autopilot/state                 (std_msgs/String)          -> pushed to GCS ROS state
  - autopilot/planned_path          (nav_msgs/Path)            -> pushed to GCS ROS state
  - map/scaled_pose                 (geometry_msgs/PoseStamped)-> pushed to GCS ROS state
  - vision/risk_report              (std_msgs/String)          -> pushed to GCS ROS state
  - vision/active_inspection_goal   (std_msgs/String)          -> pushed to GCS ROS state
  - /hazards/confirmed_3d           (pawn_interfaces/Hazard3D) -> optional, pushed to GCS ROS state
"""

from __future__ import annotations

import asyncio
import copy
import json
import math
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
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, Imu
    from std_msgs.msg import Float32, String
    from std_srvs.srv import Trigger

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

try:
    from pawn_interfaces.msg import Hazard3D

    HAZARD3D_AVAILABLE = True
except ImportError:
    Hazard3D = None
    HAZARD3D_AVAILABLE = False


def _parse_json_or_str(text: str) -> Any:
    stripped = text.strip()
    if stripped.startswith(("{", "[")):
        try:
            return json.loads(stripped)
        except ValueError:
            pass
    return text


def _encode_hud_jpeg(
    encoding: str, width: int, height: int, step: int, data: bytes
) -> bytes | None:
    if width <= 0 or height <= 0 or not data:
        return None
    enc = encoding.lower()
    arr = np.frombuffer(data, dtype=np.uint8)
    channels = 1 if enc in ("mono8", "8uc1") else 4 if enc in ("bgra8", "rgba8") else 3
    row_bytes = width * channels
    if step >= row_bytes and arr.size >= height * step:
        img = arr[: height * step].reshape((height, step))[:, :row_bytes]
    elif arr.size >= height * row_bytes:
        img = arr[: height * row_bytes].reshape((height, row_bytes))
    else:
        return None
    img = (
        img.reshape((height, width))
        if channels == 1
        else img.reshape((height, width, channels))
    )
    if enc == "rgb8":
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif enc == "bgra8":
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    elif enc == "rgba8":
        img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    elif enc not in ("bgr8", "mono8", "8uc1"):
        return None
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
    return buf.tobytes() if ok else None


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

        # ROS -> GCS feedback subscriptions
        self.sub_hud_annotated = self.create_subscription(
            Image, "vision/hud_annotated", self._on_hud_annotated, sensor_qos
        )
        self.sub_autopilot_state = self.create_subscription(
            String, "autopilot/state", self._on_autopilot_state, 10
        )
        self.sub_planned_path = self.create_subscription(
            Path, "autopilot/planned_path", self._on_planned_path, 10
        )
        self.sub_scaled_pose = self.create_subscription(
            PoseStamped, "map/scaled_pose", self._on_scaled_pose, 10
        )
        self.sub_risk_report = self.create_subscription(
            String, "vision/risk_report", self._on_risk_report, 10
        )
        self.sub_active_goal = self.create_subscription(
            String, "vision/active_inspection_goal", self._on_active_goal, 10
        )
        self.sub_hazards_3d = (
            self.create_subscription(
                Hazard3D, "/hazards/confirmed_3d", self._on_hazard_3d, 10
            )
            if HAZARD3D_AVAILABLE
            else None
        )

        # GCS -> ROS autonomy trigger service clients
        self._autonomy_clients = {
            "start_explore": self.create_client(Trigger, "autopilot/start_explore"),
            "rth": self.create_client(Trigger, "autopilot/rth"),
            "manual_override": self.create_client(Trigger, "autopilot/manual_override"),
        }

        self._lock = threading.Lock()
        self._latest_sticks: list[int] | None = None
        self._latest_sticks_time: float = 0.0
        self._ros_lock = threading.Lock()
        self._latest_hud_frame: tuple[str, int, int, int, bytes] | None = None
        self._hud_seq: int = 0
        self._hazards: dict[str, dict[str, Any]] = {}
        self._ros_state: dict[str, Any] = {}
        self._ros_state_dirty: bool = False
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

    def _on_hud_annotated(self, msg: Image) -> None:
        with self._ros_lock:
            self._latest_hud_frame = (
                msg.encoding,
                int(msg.width),
                int(msg.height),
                int(msg.step),
                bytes(msg.data),
            )
            self._hud_seq += 1

    def _on_autopilot_state(self, msg: String) -> None:
        with self._ros_lock:
            self._ros_state["autopilot_state"] = msg.data
            self._ros_state_dirty = True

    def _on_planned_path(self, msg: Path) -> None:
        pts = [
            {
                "x": round(float(p.pose.position.x), 3),
                "y": round(float(p.pose.position.y), 3),
                "z": round(float(p.pose.position.z), 3),
            }
            for p in msg.poses
        ]
        with self._ros_lock:
            self._ros_state["planned_path"] = pts
            self._ros_state_dirty = True

    def _on_scaled_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        pose = {
            "x": round(float(msg.pose.position.x), 3),
            "y": round(float(msg.pose.position.y), 3),
            "z": round(float(msg.pose.position.z), 3),
            "yaw": round(yaw, 4),
            "frame_id": msg.header.frame_id,
        }
        with self._ros_lock:
            self._ros_state["pose"] = pose
            self._ros_state_dirty = True

    def _on_risk_report(self, msg: String) -> None:
        val = _parse_json_or_str(msg.data)
        with self._ros_lock:
            self._ros_state["risk_report"] = val
            self._ros_state_dirty = True

    def _on_active_goal(self, msg: String) -> None:
        val = _parse_json_or_str(msg.data)
        with self._ros_lock:
            self._ros_state["active_perception"] = val
            self._ros_state_dirty = True

    def _on_hazard_3d(self, msg: Any) -> None:
        label = (
            getattr(msg, "hazard_type", None)
            or getattr(msg, "type", None)
            or getattr(msg, "label", None)
            or getattr(msg, "class_name", None)
            or getattr(msg, "category", None)
            or "HAZARD"
        )
        pos = getattr(msg, "position", None)
        if pos is None and hasattr(msg, "pose"):
            pose_attr = getattr(msg, "pose")
            pos = getattr(pose_attr, "position", pose_attr)
        x = float(getattr(pos, "x", getattr(msg, "x", 0.0)))
        y = float(getattr(pos, "y", getattr(msg, "y", 0.0)))
        z = float(getattr(pos, "z", getattr(msg, "z", 0.0)))
        hid = (
            getattr(msg, "id", None)
            or getattr(msg, "hazard_id", None)
            or getattr(msg, "track_id", None)
        )
        key = str(hid) if hid is not None else f"{label}:{round(x, 1)}:{round(y, 1)}"
        entry: dict[str, Any] = {
            "id": key,
            "type": str(label),
            "x": round(x, 3),
            "y": round(y, 3),
            "z": round(z, 3),
        }
        conf = getattr(msg, "confidence", None)
        if conf is not None:
            entry["confidence"] = round(float(conf), 3)
        with self._ros_lock:
            self._hazards[key] = entry
            if len(self._hazards) > 200:
                oldest = next(iter(self._hazards))
                self._hazards.pop(oldest, None)
            self._ros_state["hazards"] = list(self._hazards.values())
            self._ros_state_dirty = True

    def _on_autonomy_request(self, action: str) -> None:
        client = self._autonomy_clients.get(action)
        if client is None:
            self.get_logger().warn(f"[PAWN BRIDGE] unknown autonomy action '{action}'")
            return
        if not client.service_is_ready():
            self.get_logger().warn(
                f"[PAWN BRIDGE] autonomy service for '{action}' not ready"
            )
            return
        try:
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            self.get_logger().warn(
                f"[PAWN BRIDGE] autonomy '{action}' call failed: {exc}"
            )
            return

        def _done(fut: Any) -> None:
            try:
                res = fut.result()
                self.get_logger().info(
                    f"[PAWN BRIDGE] autonomy '{action}' -> success={res.success} msg='{res.message}'"
                )
            except Exception as exc:
                self.get_logger().warn(f"[PAWN BRIDGE] autonomy '{action}' error: {exc}")

        future.add_done_callback(_done)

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
                        on_autonomy_request=self._on_autonomy_request,
                    )
                except Exception as exc:
                    self.get_logger().warn(f"[PAWN BRIDGE] control WS reconnecting: {exc}")
                    await asyncio.sleep(1.0)

        async def ros_feedback_loop() -> None:
            last_sent_hud_seq = 0
            last_state_sent = 0.0
            while not stop_fn():
                hud_frame = None
                hud_seq = 0
                state_snapshot = None
                now = time.monotonic()

                with self._ros_lock:
                    if self._hud_seq != last_sent_hud_seq and self._latest_hud_frame is not None:
                        hud_frame = self._latest_hud_frame
                        hud_seq = self._hud_seq
                    if self._ros_state_dirty and (now - last_state_sent) >= 0.5:
                        state_snapshot = copy.deepcopy(self._ros_state)
                        self._ros_state_dirty = False

                if hud_frame is not None:
                    try:
                        jpeg_bytes = await asyncio.to_thread(_encode_hud_jpeg, *hud_frame)
                        if jpeg_bytes:
                            await asyncio.to_thread(
                                self.client.post_vision_hud, self.gcs_drone_id, jpeg_bytes
                            )
                        last_sent_hud_seq = hud_seq
                    except Exception as exc:
                        self.get_logger().warn(
                            f"[PAWN BRIDGE] post_vision_hud failed: {exc}"
                        )

                if state_snapshot is not None:
                    try:
                        await asyncio.to_thread(
                            self.client.post_ros_state, self.gcs_drone_id, state_snapshot
                        )
                        last_state_sent = time.monotonic()
                    except Exception as exc:
                        with self._ros_lock:
                            self._ros_state_dirty = True
                        self.get_logger().warn(
                            f"[PAWN BRIDGE] post_ros_state failed: {exc}"
                        )

                await asyncio.sleep(0.2)

        await asyncio.gather(
            auto_connect_loop(), video_loop(), control_loop(), ros_feedback_loop()
        )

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
