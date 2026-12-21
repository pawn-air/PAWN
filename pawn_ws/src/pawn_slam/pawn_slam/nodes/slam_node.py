"""ROS node: live metric SLAM of one drone from the topics of ``gcs_bridge`` or ``session_player``.

    ros2 run pawn_slam slam_node --ros-args -p drone_id:=1

``ns`` is drone_<drone_id> (nodes/common.py). The calibration files are those of the GCS drone (``gcs_drone``, e.g.
tello1: config/tello1_camera_info.yaml, tello1_mount.yaml); left empty, the drone named in the first telemetry message.
Tracker (ORB-SLAM3 by default) + telemetry fusion (live/pipeline.py). Only computes and publishes; it commands
nothing. Publishes, in frame ``world`` (metres, z up; x = the drone's heading when its telemetry first arrived; with
several drones each has its own, parameter ``world`` = ns/world, and global_map_node connects them):

    /tf                     world -> ns/base_link -> ns/camera_optical_frame (mount)
    /ns/slam/pose, path     PoseStamped, Path    base_link
    /ns/slam/map_points     PointCloud2          the current map, at each keyframe once its scale is known
    /ns/slam/landmarks      PointCloud2          all maps so far, well observed points with descriptors (1 Hz)
    /ns/slam/keyframe, keyframe_pose             a keyframe's keypoints (x/z, y/z, 1 and descriptors) and its
                                                 camera pose in world, same stamp: for global_map_node
    /ns/slam/debug_image, camera_info            half-size image with keypoints and state
    /ns/slam/status         String (JSON)        t, state, map_id, source ("slam"/"telemetry"/"none"), scale, ...

``source`` "telemetry" means SLAM has no pose and the position is dead reckoned from the telemetry.
"""
from __future__ import annotations

import json
import math
import signal
import tempfile
import threading
import time
from collections import deque
from pathlib import Path as FilePath

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from ..common.align import Sim3
from ..common.camera_model import PinholeCamera
from ..common.transforms import mount_from_yaml
from ..live.pipeline import LiveOutput, LiveSlam
from ..mapping.registration import MIN_OBS
from ..offline.track import debug_image, drone_config, make_tracker
from ..ros import msgs
from .common import image_topic, namespace, telemetry_topic

IMAGE_SCALE = 0.5
PATH_STEP = 0.02            # m between stored path poses
PATH_PERIOD = 0.2           # s between path messages
LANDMARK_PERIOD = 1.0       # s between landmark messages


class SlamNode(Node):
    def __init__(self, **kw) -> None:
        super().__init__("slam_node", **kw)

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.ns = ns = namespace(param("drone_id", 1))
        gcs_drone = str(param("gcs_drone", "")).strip()
        self.world = param("world", "world")
        self.fps = float(param("fps", 15.0))                # images above this rate are skipped
        self._files = {"camera": param("camera", ""), "mount": param("mount", "")}
        self._workdir = FilePath(param("workdir", "") or tempfile.mkdtemp(prefix="pawn_slam_"))
        self._tracker_name = param("tracker", "orbslam3")
        self._offset = float(param("time_offset", 0.03))   # s: telemetry time = image time + offset

        self.base, self.cam_frame = f"{ns}/base_link", f"{ns}/camera_optical_frame"
        self._pub = {k: self.create_publisher(t, f"/{ns}/slam/{k}", 5) for k, t in (
            ("pose", PoseStamped), ("path", Path), ("map_points", PointCloud2), ("landmarks", PointCloud2),
            ("keyframe", PointCloud2), ("keyframe_pose", PoseStamped), ("debug_image", Image),
            ("camera_info", CameraInfo), ("status", String))}
        self._tf = self.create_publisher(TFMessage, "/tf", 50)

        self._cond = threading.Condition()
        self._telemetry: deque[tuple[float, dict]] = deque(maxlen=500)
        self._image: tuple[float, bytes] | None = None
        self._stop = False
        self._path: deque = deque(maxlen=5000)      # [t, T_world_base, map id, T_map_cam]
        self._path_placed = None                    # (map id, scale) the stored poses of the current map have
        self._path_sent = self._landmarks_sent = 0.0
        self._new_landmarks = False
        self._count = {"images": 0, "skipped": 0, "outputs": 0}
        self._newest = self._due = -math.inf
        self._last: LiveOutput | None = None
        self.tracker = self.live = None
        if gcs_drone:
            self._setup(gcs_drone)
        else:
            self.get_logger().info("calibration: that of the drone in the first telemetry message")
        self.create_subscription(String, telemetry_topic(ns), self._on_telemetry, 50)
        self.create_subscription(CompressedImage, image_topic(ns), self._on_image, 5)
        self.create_timer(5.0, self._report)
        self._worker = threading.Thread(target=self._work, name="slam", daemon=True)
        self._worker.start()
        self.get_logger().info(f"ready, waiting for {image_topic(ns)}")

    def _setup(self, gcs_drone: str) -> None:
        """Camera, mount and tracker of GCS drone ``gcs_drone``."""
        files = []
        for name, kind in (("camera", "camera_info"), ("mount", "mount")):
            path = self._files[name]
            if not path:
                path, own = drone_config(gcs_drone, kind)
                if not own:
                    self.get_logger().warning(f"no config/{gcs_drone}_{kind}.yaml: using tello1's, distances can be "
                                              "wrong")
            files.append(path)
        camera, mount = files
        self.cam, self.mount = PinholeCamera.from_yaml(camera), mount_from_yaml(mount)
        self._cam_base = self.mount.inverse()
        self._small = msgs.scaled_camera(self.cam, IMAGE_SCALE)
        self.get_logger().info(f"GCS drone {gcs_drone}: starting {self._tracker_name} (ORB-SLAM3 loads its vocabulary "
                               f"first), files in {self._workdir}")
        tracker = make_tracker(self._tracker_name, self.cam, self.fps, self._workdir, realtime=False)
        self.live = LiveSlam(tracker, self.mount, self._offset)
        self.tracker = tracker

    # ------------------------------------------------------------- subscriptions
    def _on_telemetry(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            item = (float(d["t"]), dict(d["state"]), d.get("drone"))
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warning(f"unreadable telemetry: {e!r}", throttle_duration_sec=5.0)
            return
        with self._cond:
            self._telemetry.append(item)
            self._cond.notify()

    def _on_image(self, m: CompressedImage) -> None:
        t = msgs.to_sec(m.header.stamp)
        with self._cond:
            if t < self._newest - 1.0:
                self.get_logger().warning("images from the past (recording restarted?) are ignored: restart this node",
                                          throttle_duration_sec=5.0)
                return
            self._newest = max(self._newest, t)
            if t < self._due - 0.01:
                return
            # a schedule, not "long enough since the last one": frames come unevenly and the rate would drop
            self._due = max(self._due, t - 1.0 / self.fps) + 1.0 / self.fps
            self._count["images"] += 1
            if self._image is not None:         # the tracker is behind: keep only the newest image
                self._count["skipped"] += 1
            self._image = (t, bytes(m.data))
            self._cond.notify()

    # -------------------------------------------------------------------- worker
    def _work(self) -> None:
        rejected = 0
        while True:
            with self._cond:
                self._cond.wait_for(lambda: self._stop or self._telemetry or self._image, timeout=0.2)
                if self._stop:
                    return
                telemetry, image = list(self._telemetry), self._image
                self._telemetry.clear()
                self._image = None
            if self.live is None:                   # no calibration yet: images wait for the drone's name
                drone = next((d for _, _, d in telemetry if d), None)
                if drone is None:
                    continue
                try:
                    self._setup(str(drone))
                except Exception as e:
                    self.get_logger().fatal(f"cannot start SLAM for {drone}: {type(e).__name__}: {e}")
                    return
            try:
                for t, state, _ in telemetry:
                    self.live.add_telemetry(t, state)
                if image is not None:
                    img = cv2.imdecode(np.frombuffer(image[1], np.uint8), cv2.IMREAD_COLOR)
                    if img is None:
                        self.get_logger().warning("undecodable image", throttle_duration_sec=5.0)
                    elif img.shape[:2] != (self.cam.height, self.cam.width):
                        self.get_logger().error(
                            f"image {img.shape[1]}x{img.shape[0]}, calibration {self.cam.width}x{self.cam.height}: "
                            "ignored", throttle_duration_sec=5.0)
                    else:
                        self.live.add_image(image[0], img)
                outputs = self.live.poll()
                if len(self.live.fusion.rejected) > rejected:
                    rejected = len(self.live.fusion.rejected)
                    self.get_logger().warning("SLAM did not follow the motion the telemetry measured: position from "
                                              "telemetry until the map fits again")
            except Exception as e:                  # e.g. the ORB-SLAM3 process died: a new map, same position
                if self._stop or not rclpy.ok():
                    return
                self.get_logger().error(f"{type(e).__name__}: {e}; restarting the tracker")
                time.sleep(1.0)
                try:
                    self.tracker.reset()
                except Exception as e2:
                    self.get_logger().fatal(f"tracker restart failed, no more SLAM: {e2}")
                    return
                continue
            for out in outputs:
                try:
                    self._publish(out)
                except Exception as e:              # a message problem must not cost the map
                    if self._stop or not rclpy.ok():
                        return
                    self.get_logger().error(f"publishing: {type(e).__name__}: {e}", throttle_duration_sec=5.0)

    def _publish(self, o: LiveOutput) -> None:
        r, f, t = o.result, o.fused, o.result.t
        self._last = o
        self._count["outputs"] += 1
        if f.T_world_base is not None:
            self._tf.publish(msgs.tf_message([msgs.transform(t, self.world, self.base, f.T_world_base),
                                              msgs.transform(t, self.base, self.cam_frame, self.mount)]))
            self._pub["pose"].publish(msgs.pose_stamped(t, self.world, f.T_world_base))
            if not self._path or np.linalg.norm(f.T_world_base.t - self._path[-1][1].t) >= PATH_STEP:
                self._path.append([t, f.T_world_base, r.map_id if f.source == "slam" else None, r.T_map_cam])
            if o.map_to_world is not None:
                self._replace_path(r.map_id, o.map_to_world)
            if time.monotonic() - self._path_sent >= PATH_PERIOD:
                self._path_sent = time.monotonic()
                self._pub["path"].publish(
                    msgs.path(t, self.world, [x[0] for x in self._path], [x[1] for x in self._path]))
        if o.landmarks is not None and o.map_to_world is not None:
            self._pub["map_points"].publish(
                msgs.pointcloud_xyz(t, self.world, o.map_to_world.points(o.landmarks.xyz)))
            self._pub["keyframe_pose"].publish(
                msgs.pose_stamped(t, self.world, o.map_to_world.pose(r.T_map_cam)))
            rays = np.column_stack([o.features.xn, np.ones(len(o.features))])
            self._pub["keyframe"].publish(msgs.descriptor_cloud(t, self.cam_frame, rays, o.features.des))
            self._new_landmarks = True
        if self._new_landmarks and time.monotonic() - self._landmarks_sent >= LANDMARK_PERIOD:
            self._landmarks_sent, self._new_landmarks = time.monotonic(), False
            lm = self.live.drone_map.landmarks()
            ok = lm.n_obs >= MIN_OBS
            self._pub["landmarks"].publish(msgs.descriptor_cloud(t, self.world, lm.xyz[ok], lm.des[ok]))
        self._pub["debug_image"].publish(msgs.image(t, self.cam_frame, debug_image(o.image, r, IMAGE_SCALE)))
        self._pub["camera_info"].publish(msgs.camera_info(t, self.cam_frame, self._small))

        def num(x):
            return None if math.isnan(x) else round(x, 4)
        self._pub["status"].publish(String(data=json.dumps({
            "t": t, "state": r.state.value, "map_id": r.map_id, "inliers": r.n_inliers, "source": f.source,
            "scale": num(f.scale), "scale_sigma": num(f.scale_sigma)})))

    def _replace_path(self, map_id: int, placed: Sim3) -> None:
        """When the current map got a better scale (by 1 % or more), its part of the drawn path follows."""
        if self._path_placed is not None and self._path_placed[0] == map_id:
            if abs(placed.s / self._path_placed[1] - 1) < 0.01:
                return
            for x in self._path:
                if x[2] == map_id:
                    x[1] = placed.pose(x[3]) @ self._cam_base
        self._path_placed = (map_id, placed.s)

    def _report(self) -> None:
        c, o = self._count, self._last
        self._count = dict.fromkeys(c, 0)
        if c["images"] or c["outputs"]:
            where = "no pose yet" if o is None or o.fused.T_world_base is None else \
                "position " + " ".join(f"{v:+.2f}" for v in o.fused.T_world_base.t) + f" m ({o.fused.source})"
            self.get_logger().info(f"{c['images'] / 5:.1f} img/s, {c['skipped']} dropped, "
                                   f"{'-' if o is None else o.result.state.value}, {where}")

    def destroy_node(self) -> None:
        with self._cond:
            self._stop = True
            self._cond.notify()
        self._worker.join(timeout=3)
        if self.tracker is not None:
            self.tracker.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamNode()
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
