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
  - map/scaled_pose                 (geometry_msgs/PoseStamped)-> pushed to GCS ROS state (primary pose)
  - slam/pose                       (geometry_msgs/PoseStamped)-> fallback pose when scaled_pose is stale
  - slam/tracking_state             (std_msgs/String)          -> pushed to GCS ROS state as slam_state
  - /global_map/pointcloud          (sensor_msgs/PointCloud2)  -> decimated 2D [x, y] map_points
  - /autopilot/frontiers            (visualization_msgs/MarkerArray) -> frontiers_count for pre-flight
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
import struct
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
    from sensor_msgs.msg import Image, Imu, PointCloud2
    from std_msgs.msg import Float32, String
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import MarkerArray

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
    encoding: str,
    width: int,
    height: int,
    step: int,
    data: bytes,
    max_width: int = 640,
    jpeg_quality: int = 65,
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
    if max_width > 0 and width > max_width:
        scale = max_width / float(width)
        new_h = max(1, int(round(height * scale)))
        img = cv2.resize(img, (max_width, new_h), interpolation=cv2.INTER_AREA)
    quality = max(10, min(95, int(jpeg_quality)))
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes() if ok else None


def _extract_xy_from_pointcloud2(msg: Any, max_points: int = 500) -> list[list[float]]:
    """Decode and decimate 2D [x, y] float32 points from sensor_msgs/PointCloud2."""
    if max_points <= 0:
        return []
    fields = getattr(msg, "fields", None) or ()
    offsets = {f.name: f.offset for f in fields}
    if "x" not in offsets or "y" not in offsets:
        return []
    step = int(getattr(msg, "point_step", 0))
    if step <= 0:
        return []
    raw_data = getattr(msg, "data", b"")
    if not raw_data:
        return []
    ox, oy = int(offsets["x"]), int(offsets["y"])
    fmt = ">f" if getattr(msg, "is_bigendian", False) else "<f"
    data = memoryview(raw_data)
    total = len(data) // step
    if total <= 0:
        return []
    stride = max(1, total // max_points)
    pts: list[list[float]] = []
    for i in range(0, total, stride):
        base = i * step
        if base + ox + 4 > len(data) or base + oy + 4 > len(data):
            break
        x = struct.unpack_from(fmt, data, base + ox)[0]
        y = struct.unpack_from(fmt, data, base + oy)[0]
        if math.isfinite(x) and math.isfinite(y):
            pts.append([round(float(x), 2), round(float(y), 2)])
            if len(pts) >= max_points:
                break
    return pts


def _append_trail_point(
    trail: list[list[float] | None],
    x: float,
    y: float,
    min_step_m: float = 0.05,
    max_points: int = 400,
    max_jump_m: float = 1.5,
) -> bool:
    """Append a 2D [x, y] point to trail, inserting a None break on large SLAM jumps."""
    if not (math.isfinite(x) and math.isfinite(y)):
        return False
    if trail and trail[-1] is not None:
        dist = math.hypot(x - trail[-1][0], y - trail[-1][1])
        if dist < min_step_m:
            return False
        if max_jump_m > 0 and dist > max_jump_m:
            trail.append(None)
    trail.append([round(float(x), 3), round(float(y), 3)])
    if max_points > 0 and len(trail) > max_points:
        del trail[: len(trail) - max_points]
        while trail and trail[0] is None:
            trail.pop(0)
    return True


def _count_frontiers_marker_array(msg: Any) -> int:
    """Count active frontier points inside a MarkerArray, ignoring DELETE/DELETEALL markers."""
    count = 0
    for marker in getattr(msg, "markers", None) or ():
        if int(getattr(marker, "action", 0)) >= 2:
            continue
        pts = getattr(marker, "points", None)
        if pts:
            count += len(pts)
        else:
            count += 1
    return count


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
        # off by default: only a human presses Connect in the GCS (true = this node presses it, retrying)
        self.declare_parameter("auto_connect", False)
        self.declare_parameter("max_speed_xy", 0.6)
        self.declare_parameter("max_speed_z", 0.4)
        self.declare_parameter("max_yaw_rate", 1.0)
        self.declare_parameter("stick_limit", 50)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("hud_max_width", 640)
        self.declare_parameter("hud_jpeg_quality", 65)
        self.declare_parameter("map_points_max", 500)
        self.declare_parameter("map_points_min_interval_sec", 1.0)
        self.declare_parameter("trail_min_step_m", 0.05)
        self.declare_parameter("trail_max_points", 400)
        self.declare_parameter("trail_max_jump_m", 1.5)
        self.declare_parameter("scaled_pose_priority_sec", 2.0)

        self.drone_id = int(self.get_parameter("drone_id").value)
        self.gcs_url = str(self.get_parameter("gcs_url").value)
        self.gcs_drone_id = str(self.get_parameter("gcs_drone_id").value).strip()
        self.auto_connect = bool(self.get_parameter("auto_connect").value)
        self.max_speed_xy = float(self.get_parameter("max_speed_xy").value)
        self.max_speed_z = float(self.get_parameter("max_speed_z").value)
        self.max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        self.stick_limit = int(self.get_parameter("stick_limit").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.hud_max_width = int(self.get_parameter("hud_max_width").value)
        self.hud_jpeg_quality = int(self.get_parameter("hud_jpeg_quality").value)
        self.map_points_max = int(self.get_parameter("map_points_max").value)
        self.map_points_min_interval_sec = float(
            self.get_parameter("map_points_min_interval_sec").value
        )
        self.trail_min_step_m = float(self.get_parameter("trail_min_step_m").value)
        self.trail_max_points = int(self.get_parameter("trail_max_points").value)
        self.trail_max_jump_m = float(self.get_parameter("trail_max_jump_m").value)
        self.scaled_pose_priority_sec = float(
            self.get_parameter("scaled_pose_priority_sec").value
        )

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
        self.sub_slam_pose = self.create_subscription(
            PoseStamped, "slam/pose", self._on_slam_pose, 10
        )
        self.sub_slam_tracking_state = self.create_subscription(
            String, "slam/tracking_state", self._on_slam_tracking_state, 10
        )
        self.sub_pointcloud = self.create_subscription(
            PointCloud2, "/global_map/pointcloud", self._on_pointcloud, 5
        )
        self.sub_frontiers = self.create_subscription(
            MarkerArray, "/autopilot/frontiers", self._on_frontiers, 10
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
        self._trail: list[list[float] | None] = []
        self._last_pose_source: str = ""
        self._last_scaled_pose_mono: float = 0.0
        self._last_pointcloud_mono: float = 0.0
        self._pending_autonomy_results: list[dict[str, Any]] = []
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

    def _record_pose(self, msg: PoseStamped, source: str) -> None:
        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        now_t = time.time()
        pose = {
            "x": round(x, 3),
            "y": round(y, 3),
            "z": round(z, 3),
            "yaw": round(yaw, 4),
            "frame_id": msg.header.frame_id,
            "source": source,
            "t": now_t,
        }
        with self._ros_lock:
            self._ros_state["pose"] = pose
            self._ros_state["pose_updated_at"] = now_t
            if self._last_pose_source and self._last_pose_source != source:
                if self._trail and self._trail[-1] is not None:
                    self._trail.append(None)
            self._last_pose_source = source
            if _append_trail_point(
                self._trail,
                x,
                y,
                self.trail_min_step_m,
                self.trail_max_points,
                self.trail_max_jump_m,
            ):
                self._ros_state["trail"] = list(self._trail)
            self._ros_state_dirty = True

    def _on_scaled_pose(self, msg: PoseStamped) -> None:
        self._last_scaled_pose_mono = time.monotonic()
        self._record_pose(msg, "scaled")

    def _on_slam_pose(self, msg: PoseStamped) -> None:
        if (time.monotonic() - self._last_scaled_pose_mono) > self.scaled_pose_priority_sec:
            self._record_pose(msg, "raw_slam")

    def _on_slam_tracking_state(self, msg: String) -> None:
        state = msg.data.strip().upper()
        with self._ros_lock:
            self._ros_state["slam_state"] = state
            self._ros_state["slam_state_at"] = time.time()
            self._ros_state_dirty = True

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        now = time.monotonic()
        if (now - self._last_pointcloud_mono) < self.map_points_min_interval_sec:
            return
        self._last_pointcloud_mono = now
        pts = _extract_xy_from_pointcloud2(msg, max_points=self.map_points_max)
        with self._ros_lock:
            self._ros_state["map_points"] = pts
            self._ros_state["map_points_count"] = len(pts)
            self._ros_state_dirty = True

    def _on_frontiers(self, msg: MarkerArray) -> None:
        count = _count_frontiers_marker_array(msg)
        with self._ros_lock:
            self._ros_state["frontiers_count"] = count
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

    def _enqueue_autonomy_result(self, action: str, success: bool, message: str) -> None:
        entry = {
            "action": str(action),
            "success": bool(success),
            "message": str(message),
            "t": time.time(),
        }
        with self._ros_lock:
            self._pending_autonomy_results.append(entry)
            self._ros_state["last_autonomy_result"] = entry
            self._ros_state_dirty = True

    def _on_autonomy_request(self, action: str) -> None:
        client = self._autonomy_clients.get(action)
        if client is None:
            msg = f"Unknown autonomy action '{action}'"
            self.get_logger().warn(f"[PAWN BRIDGE] {msg}")
            self._enqueue_autonomy_result(action, False, msg)
            return
        if not client.service_is_ready():
            msg = f"Autopilot service '{action}' not ready (is pawn_autopilot running?)"
            self.get_logger().warn(f"[PAWN BRIDGE] {msg}")
            self._enqueue_autonomy_result(action, False, msg)
            return
        try:
            future = client.call_async(Trigger.Request())
        except Exception as exc:
            msg = f"Service call failed: {exc}"
            self.get_logger().warn(f"[PAWN BRIDGE] autonomy '{action}' {msg}")
            self._enqueue_autonomy_result(action, False, msg)
            return

        def _done(fut: Any) -> None:
            try:
                res = fut.result()
                self.get_logger().info(
                    f"[PAWN BRIDGE] autonomy '{action}' -> success={res.success} msg='{res.message}'"
                )
                self._enqueue_autonomy_result(action, bool(res.success), str(res.message))
            except Exception as exc:
                msg = f"Service error: {exc}"
                self.get_logger().warn(f"[PAWN BRIDGE] autonomy '{action}' {msg}")
                self._enqueue_autonomy_result(action, False, msg)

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
                autonomy_results: list[dict[str, Any]] = []
                now = time.monotonic()

                with self._ros_lock:
                    if self._hud_seq != last_sent_hud_seq and self._latest_hud_frame is not None:
                        hud_frame = self._latest_hud_frame
                        hud_seq = self._hud_seq
                    if self._pending_autonomy_results:
                        autonomy_results = self._pending_autonomy_results
                        self._pending_autonomy_results = []
                    if self._ros_state_dirty and (now - last_state_sent) >= 0.4:
                        state_snapshot = copy.deepcopy(self._ros_state)
                        self._ros_state_dirty = False

                for res in autonomy_results:
                    try:
                        await asyncio.to_thread(
                            self.client.post_autonomy_result,
                            self.gcs_drone_id,
                            res["action"],
                            res["success"],
                            res["message"],
                        )
                    except Exception as exc:
                        self.get_logger().warn(
                            f"[PAWN BRIDGE] post_autonomy_result failed: {exc}"
                        )

                if hud_frame is not None:
                    try:
                        jpeg_bytes = await asyncio.to_thread(
                            _encode_hud_jpeg,
                            *hud_frame,
                            max_width=self.hud_max_width,
                            jpeg_quality=self.hud_jpeg_quality,
                        )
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

                await asyncio.sleep(0.1)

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
