"""ROS node: one map from all drones (mapping/global_map.py), from the topics of their slam_nodes.

    ros2 run pawn_slam global_map_node --ros-args -p drones:="[drone_1, drone_2]"

Frame ``world`` is the global frame: the world of the first drone. Publishes:

    /global_map/pointcloud   PointCloud2  x, y, z (m) and drone (index in ``drones``); latched, 1 Hz while it changes
    /global_map/status       String       JSON: points, and for each drone if it is placed, where, on how many matches
    /tf_static               world -> ns/world for each placed drone

A drone that has not seen anything the others have seen is not placed: no TF, no points, status placed: false.
Service /global_map/save (std_srvs/Trigger) writes the map as a PLY file into the folder ``output``.
"""
from __future__ import annotations

import json
import math
import signal
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from ..common.transforms import rot_to_rpy
from ..mapping.cloud import write_ply
from ..mapping.global_map import GlobalMap
from ..mapping.registration import MIN_OBS
from ..ros import msgs
from ..tracking.base import Features, Landmarks

WORLD = "world"


class GlobalMapNode(Node):
    def __init__(self, **kw) -> None:
        super().__init__("global_map_node", **kw)
        self.drones = list(self.declare_parameter("drones", ["drone_1"]).value)
        voxel = float(self.declare_parameter("voxel", 0.05).value)
        self.output = Path(self.declare_parameter("output", str(Path.home() / "pawn_maps")).value).expanduser()
        self.map = GlobalMap(self.drones, voxel)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_cloud = self.create_publisher(PointCloud2, "/global_map/pointcloud", latched)
        self._pub_status = self.create_publisher(String, "/global_map/status", latched)
        self._pub_tf = self.create_publisher(TFMessage, "/tf_static", latched)
        self._frames: dict[str, str] = {}           # drone -> the frame of its landmarks
        self._waiting: dict[str, OrderedDict] = {d: OrderedDict() for d in self.drones}     # stamp -> half a keyframe
        self._placed: set[str] = set()
        self._changed, self._t = False, 0.0
        self._xyz, self._who = np.empty((0, 3)), np.empty(0)
        for d in self.drones:
            self.create_subscription(PointCloud2, f"/{d}/slam/landmarks", lambda m, d=d: self._on_landmarks(d, m), 2)
            self.create_subscription(PointCloud2, f"/{d}/slam/keyframe", lambda m, d=d: self._on_keyframe(d, m), 10)
            self.create_subscription(PoseStamped, f"/{d}/slam/keyframe_pose",
                                     lambda m, d=d: self._on_keyframe(d, m), 10)
        self.create_service(Trigger, "/global_map/save", self._save)
        self.create_timer(1.0, self._publish)
        self.get_logger().info(f"drones {', '.join(self.drones)}; global frame: where {self.drones[0]} took off")

    def _on_landmarks(self, drone: str, m: PointCloud2) -> None:
        xyz, des = msgs.from_descriptor_cloud(m)
        self._frames[drone] = m.header.frame_id
        self.map.set_points(drone, Landmarks(xyz, des, np.full(len(xyz), MIN_OBS)))     # slam_node filtered them
        self._changed, self._t = True, msgs.to_sec(m.header.stamp)

    def _on_keyframe(self, drone: str, m: PointCloud2 | PoseStamped) -> None:
        """Features and pose of a keyframe come as two messages with one stamp, in any order."""
        key, waiting = (m.header.stamp.sec, m.header.stamp.nanosec), self._waiting[drone]
        other = waiting.pop(key, None)
        if other is None or isinstance(other, type(m)):
            waiting[key] = m
            while len(waiting) > 20:
                waiting.popitem(last=False)
            return
        cloud, pose = (m, other) if isinstance(m, PointCloud2) else (other, m)
        rays, des = msgs.from_descriptor_cloud(cloud)
        if self.map.add_keyframe(drone, Features(rays[:, :2], des), msgs.from_pose_msg(pose.pose)):
            self._changed = True

    def _publish(self) -> None:
        if not self._changed:
            return
        self._changed = False
        placed, pairs = self.map.placed(), self.map.alignments()
        self._xyz, self._who = self.map.cloud(placed)
        self._pub_cloud.publish(msgs.pointcloud_xyzv(self._t, WORLD, self._xyz, self._who, "drone"))
        tf, status = [], {}
        for d in self.drones:
            p = placed.get(d)
            matches = sum(x.n for k, x in pairs.items() if d in k)
            status[d] = {"placed": p is not None and d in self._frames, "matches": matches}
            if p is None or d not in self._frames:
                continue
            T = self.map.rigid(d, p)
            status[d].update(x=round(T.t[0], 3), y=round(T.t[1], 3), z=round(T.t[2], 3), scale=round(p.s, 3),
                             yaw_deg=round(math.degrees(rot_to_rpy(T.R)[2]), 1))
            if self._frames[d] != WORLD:
                tf.append(msgs.transform(self._t, WORLD, self._frames[d], T))
            if d not in self._placed:
                self._placed.add(d)
                self.get_logger().info(f"{d} placed" + ("" if d == self.drones[0] else
                                       f": x {T.t[0]:+.2f} y {T.t[1]:+.2f} z {T.t[2]:+.2f} m, "
                                       f"yaw {status[d]['yaw_deg']:+.1f} deg ({matches} keyframes)"))
        if tf:
            self._pub_tf.publish(msgs.tf_message(tf))
        self._pub_status.publish(String(data=json.dumps({"t": self._t, "points": len(self._xyz), "drones": status})))

    def _save(self, _request, response):
        if not len(self._xyz):
            response.success, response.message = False, "the map is still empty"
            return response
        path = self.output / time.strftime("global_map_%Y%m%d_%H%M%S.ply")
        try:
            self.output.mkdir(parents=True, exist_ok=True)
            write_ply(path, self._xyz)
        except OSError as e:
            response.success, response.message = False, f"could not write {path}: {e}"
            return response
        response.success, response.message = True, f"{len(self._xyz)} points written to {path}"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GlobalMapNode()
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
