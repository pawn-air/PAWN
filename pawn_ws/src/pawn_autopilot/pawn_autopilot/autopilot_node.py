"""ROS 2 node wrapping AutopilotController for PAWN autonomous exploration and RTH.

Subscribed topics:
  - map/scaled_pose (geometry_msgs/PoseStamped)   [or slam/pose via param]
  - /autopilot/frontiers (visualization_msgs/MarkerArray)
  - map/closest_obstacle (geometry_msgs/Vector3Stamped)
  - map/collision_warning (std_msgs/Bool)
  - /global_map/pointcloud (sensor_msgs/PointCloud2)
  - gcs/battery (std_msgs/Float32)
  - /hazards/confirmed_3d (pawn_interfaces/Hazard3D, optional until pawn_interfaces is built)
  - vision/active_inspection_goal (std_msgs/String)

Published topics:
  - autopilot/planned_path (nav_msgs/Path)
  - autopilot/cmd_vel (geometry_msgs/Twist)
  - autopilot/state (std_msgs/String)
  - autopilot/command (std_msgs/String)

Services:
  - autopilot/start_explore (std_srvs/Trigger)
  - autopilot/rth (std_srvs/Trigger)
  - autopilot/manual_override (std_srvs/Trigger)
"""

from __future__ import annotations

import struct

from pawn_autopilot.controller import (
    AutopilotConfig,
    AutopilotController,
    parse_active_inspection_goals_json,
)
from pawn_autopilot.models import Frontier, HazardZone, Pose3D, Vec3, yaw_from_quaternion

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Float32, String
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import MarkerArray

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

try:
    from pawn_interfaces.msg import Hazard3D

    INTERFACES_AVAILABLE = True
except ImportError:
    INTERFACES_AVAILABLE = False


# Default exclusion radii (meters) by hazard type (FR-036)
HAZARD_BUFFER_RADII = {
    "FIRE": 1.2,
    "SMOKE": 1.0,
    "FALL_RISK": 1.0,
    "CRACK": 0.4,
    "HUMAN": 0.6,
}


def _extract_xyz_from_pointcloud2(msg: PointCloud2, max_points: int = 4000) -> list[Vec3]:
    """Decode x, y, z float32 fields from sensor_msgs/PointCloud2 without extra deps."""
    offsets = {f.name: f.offset for f in msg.fields}
    if not {"x", "y", "z"}.issubset(offsets):
        return []
    ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
    step = msg.point_step
    if step <= 0:
        return []
    data = memoryview(msg.data)
    total = len(data) // step
    stride = max(1, total // max_points)
    pts: list[Vec3] = []
    for i in range(0, total, stride):
        base = i * step
        x = struct.unpack_from("<f", data, base + ox)[0]
        y = struct.unpack_from("<f", data, base + oy)[0]
        z = struct.unpack_from("<f", data, base + oz)[0]
        if x == x and y == y and z == z:  # filter NaN
            pts.append(Vec3(float(x), float(y), float(z)))
    return pts


class PawnAutopilotNode(Node if ROS2_AVAILABLE else object):
    def __init__(self) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError("ROS 2 (rclpy) is not installed in the current environment.")

        super().__init__("pawn_autopilot_node")

        self.declare_parameter("drone_id", 1)
        self.declare_parameter("pose_topic", "map/scaled_pose")
        self.declare_parameter("control_rate_hz", 10.0)
        self.declare_parameter("max_speed_xy", 0.5)
        self.declare_parameter("max_speed_z", 0.35)
        self.declare_parameter("low_battery_rth_pct", 20.0)
        self.declare_parameter("auto_takeoff_on_explore", False)
        self.declare_parameter("auto_land_on_rth", False)

        self.drone_id = int(self.get_parameter("drone_id").value)
        pose_topic = str(self.get_parameter("pose_topic").value)
        rate_hz = float(self.get_parameter("control_rate_hz").value)

        cfg = AutopilotConfig(
            max_speed_xy=float(self.get_parameter("max_speed_xy").value),
            max_speed_z=float(self.get_parameter("max_speed_z").value),
            low_battery_rth_pct=float(self.get_parameter("low_battery_rth_pct").value),
            auto_takeoff_on_explore=bool(self.get_parameter("auto_takeoff_on_explore").value),
            auto_land_on_rth=bool(self.get_parameter("auto_land_on_rth").value),
        )
        self.controller = AutopilotController(config=cfg)
        self._hazards_by_id: dict[int, HazardZone] = {}
        self._map_frame = "world"

        # Subscribers
        self.create_subscription(PoseStamped, pose_topic, self._on_pose, 10)
        self.create_subscription(MarkerArray, "/autopilot/frontiers", self._on_frontiers, 10)
        self.create_subscription(Vector3Stamped, "map/closest_obstacle", self._on_closest_obstacle, 10)
        self.create_subscription(Bool, "map/collision_warning", self._on_collision_warning, 10)
        self.create_subscription(PointCloud2, "/global_map/pointcloud", self._on_pointcloud, 5)
        self.create_subscription(Float32, "gcs/battery", self._on_battery, 10)
        self.create_subscription(
            String, "vision/active_inspection_goal", self._on_active_inspection_goal, 10
        )

        if INTERFACES_AVAILABLE:
            self.create_subscription(Hazard3D, "/hazards/confirmed_3d", self._on_hazard, 10)
        else:
            self.get_logger().warn(
                "[PAWN AUTOPILOT] 'pawn_interfaces' not installed yet; /hazards/confirmed_3d avoidance disabled."
            )

        # Publishers
        self.pub_cmd_vel = self.create_publisher(Twist, "autopilot/cmd_vel", 10)
        self.pub_path = self.create_publisher(Path, "autopilot/planned_path", 10)
        self.pub_state = self.create_publisher(String, "autopilot/state", 10)
        self.pub_command = self.create_publisher(String, "autopilot/command", 10)

        # Services
        self.create_service(Trigger, "autopilot/start_explore", self._srv_start_explore)
        self.create_service(Trigger, "autopilot/rth", self._srv_rth)
        self.create_service(Trigger, "autopilot/manual_override", self._srv_manual_override)

        self._last_collision_warning = False
        self._last_closest_vec: Vec3 | None = None

        self.create_timer(1.0 / max(1.0, rate_hz), self._on_timer)
        self.get_logger().info(f"[PAWN AUTOPILOT] Online for drone_id={self.drone_id}")

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id:
            self._map_frame = msg.header.frame_id
        p = msg.pose.position
        q = msg.pose.orientation
        pose = Pose3D(
            position=Vec3(float(p.x), float(p.y), float(p.z)),
            yaw=yaw_from_quaternion(q.x, q.y, q.z, q.w),
        )
        self.controller.update_pose(pose, self._now_sec())

    def _on_frontiers(self, msg: MarkerArray) -> None:
        frontiers: list[Frontier] = []
        for marker in msg.markers:
            if marker.points:
                for pt in marker.points:
                    frontiers.append(Frontier(position=Vec3(float(pt.x), float(pt.y), float(pt.z))))
            else:
                p = marker.pose.position
                frontiers.append(Frontier(position=Vec3(float(p.x), float(p.y), float(p.z))))
        self.controller.update_frontiers(frontiers)

    def _on_closest_obstacle(self, msg: Vector3Stamped) -> None:
        v = msg.vector
        self._last_closest_vec = Vec3(float(v.x), float(v.y), float(v.z))
        self.controller.update_closest_obstacle(self._last_closest_vec, self._last_collision_warning)

    def _on_collision_warning(self, msg: Bool) -> None:
        self._last_collision_warning = bool(msg.data)
        self.controller.update_closest_obstacle(self._last_closest_vec, self._last_collision_warning)

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        pts = _extract_xyz_from_pointcloud2(msg)
        self.controller.update_obstacles(pts)

    def _on_battery(self, msg: Float32) -> None:
        self.controller.update_battery(float(msg.data))

    def _on_active_inspection_goal(self, msg: String) -> None:
        goals = parse_active_inspection_goals_json(msg.data)
        self.controller.update_active_inspection_goals(goals, self._now_sec())

    def _on_hazard(self, msg) -> None:
        h_type = str(msg.hazard_type).upper()
        radius = HAZARD_BUFFER_RADII.get(h_type, 0.75)
        zone = HazardZone(
            hazard_id=int(msg.hazard_id),
            hazard_type=h_type,
            position=Vec3(float(msg.position.x), float(msg.position.y), float(msg.position.z)),
            radius=radius,
            severity=float(msg.severity_score),
        )
        self._hazards_by_id[zone.hazard_id] = zone
        self.controller.update_hazards(list(self._hazards_by_id.values()))

    def _flush_pending_commands(self) -> None:
        for command in self.controller.pop_pending_commands():
            msg = String()
            msg.data = command
            self.pub_command.publish(msg)

    def _srv_start_explore(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok = self.controller.start_exploration(self._now_sec())
        self._flush_pending_commands()
        resp.success = ok
        resp.message = "Exploration started" if ok else "Cannot start exploration: no valid pose yet"
        return resp

    def _srv_rth(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok = self.controller.trigger_rth()
        self._flush_pending_commands()
        resp.success = ok
        resp.message = "RTH engaged" if ok else "Cannot start RTH: no valid home/current pose"
        return resp

    def _srv_manual_override(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self.controller.manual_override()
        self._flush_pending_commands()
        resp.success = True
        resp.message = "Manual override active; autonomy suspended"
        return resp

    def _on_timer(self) -> None:
        cmd = self.controller.step(self._now_sec())
        self._flush_pending_commands()

        twist = Twist()
        twist.linear.x = float(cmd.vx)
        twist.linear.y = float(cmd.vy)
        twist.linear.z = float(cmd.vz)
        twist.angular.z = float(cmd.wz)
        self.pub_cmd_vel.publish(twist)

        state_msg = String()
        state_msg.data = self.controller.mode.value
        self.pub_state.publish(state_msg)

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self._map_frame
        if self.controller.active_path:
            waypoints = list(self.controller.active_path)
            if self.controller.current_pose is not None:
                waypoints.insert(0, self.controller.current_pose.position)
            for wp in waypoints:
                ps = PoseStamped()
                ps.header = path_msg.header
                ps.pose.position.x = wp.x
                ps.pose.position.y = wp.y
                ps.pose.position.z = wp.z
                ps.pose.orientation.w = 1.0
                path_msg.poses.append(ps)
        self.pub_path.publish(path_msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PawnAutopilotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
