"""ROS node: live metric SLAM of one drone from the topics of ``gcs_bridge`` or ``session_player``.

    ros2 run pawn_slam slam_node --ros-args -p drone:=tello1

Tracker (ORB-SLAM3 by default) + telemetry fusion (live/pipeline.py). Only computes and publishes; it commands
nothing. Publishes, in frame ``world`` (metres, z up; x = the drone's heading when its telemetry first arrived):

    /tf                     world -> ns/base_link -> ns/camera_optical_frame (mount)
    /ns/slam/pose, path     PoseStamped, Path    base_link
    /ns/slam/map_points     PointCloud2          the current map, at each keyframe once its scale is known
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

from ..common.camera_model import PinholeCamera
from ..common.transforms import mount_from_yaml
from ..live.pipeline import LiveOutput, LiveSlam
from ..offline.track import config_path, debug_image, make_tracker
from ..ros import msgs
from .common import image_topic, telemetry_topic

WORLD = "world"
IMAGE_SCALE = 0.5
PATH_STEP = 0.02            # m between stored path poses
PATH_PERIOD = 0.2           # s between path messages


class SlamNode(Node):
    def __init__(self, **kw) -> None:
        super().__init__("slam_node", **kw)

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.ns = ns = param("drone", "tello1")
        self.fps = float(param("fps", 15.0))                # images above this rate are skipped
        camera = param("camera", "") or config_path("tello1_camera_info.yaml")
        mount = param("mount", "") or config_path("tello1_mount.yaml")
        self.cam, self.mount = PinholeCamera.from_yaml(camera), mount_from_yaml(mount)
        self._small = msgs.scaled_camera(self.cam, IMAGE_SCALE)
        workdir = FilePath(param("workdir", "") or tempfile.mkdtemp(prefix="pawn_slam_"))
        tracker = param("tracker", "orbslam3")
        offset = float(param("time_offset", 0.03))          # s: telemetry time = image time + offset

        self.base, self.cam_frame = f"{ns}/base_link", f"{ns}/camera_optical_frame"
        self._pub = {k: self.create_publisher(t, f"/{ns}/slam/{k}", 5) for k, t in (
            ("pose", PoseStamped), ("path", Path), ("map_points", PointCloud2), ("debug_image", Image),
            ("camera_info", CameraInfo), ("status", String))}
        self._tf = self.create_publisher(TFMessage, "/tf", 50)

        self._cond = threading.Condition()
        self._telemetry: deque[tuple[float, dict]] = deque(maxlen=500)
        self._image: tuple[float, bytes] | None = None
        self._stop = False
        self._path: deque = deque(maxlen=5000)
        self._path_sent = 0.0
        self._count = {"images": 0, "skipped": 0, "outputs": 0}
        self._newest = self._due = -math.inf
        self._last: LiveOutput | None = None

        self.get_logger().info(f"starting {tracker} (ORB-SLAM3 loads its vocabulary first), files in {workdir}")
        self.tracker = make_tracker(tracker, self.cam, self.fps, workdir, realtime=False)
        self.live = LiveSlam(self.tracker, self.mount, offset)
        self.create_subscription(String, telemetry_topic(ns), self._on_telemetry, 50)
        self.create_subscription(CompressedImage, image_topic(ns), self._on_image, 5)
        self.create_timer(5.0, self._report)
        self._worker = threading.Thread(target=self._work, name="slam", daemon=True)
        self._worker.start()
        self.get_logger().info(f"ready, waiting for {image_topic(ns)}")

    # ------------------------------------------------------------- subscriptions
    def _on_telemetry(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            item = (float(d["t"]), dict(d["state"]))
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
        while True:
            with self._cond:
                self._cond.wait_for(lambda: self._stop or self._telemetry or self._image, timeout=0.2)
                if self._stop:
                    return
                telemetry, image = list(self._telemetry), self._image
                self._telemetry.clear()
                self._image = None
            try:
                for t, state in telemetry:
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
                for out in self.live.poll():
                    self._publish(out)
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

    def _publish(self, o: LiveOutput) -> None:
        r, f, t = o.result, o.fused, o.result.t
        self._last = o
        self._count["outputs"] += 1
        if f.T_world_base is not None:
            self._tf.publish(msgs.tf_message([msgs.transform(t, WORLD, self.base, f.T_world_base),
                                              msgs.transform(t, self.base, self.cam_frame, self.mount)]))
            self._pub["pose"].publish(msgs.pose_stamped(t, WORLD, f.T_world_base))
            if not self._path or np.linalg.norm(f.T_world_base.t - self._path[-1][1].t) >= PATH_STEP:
                self._path.append((t, f.T_world_base))
            if time.monotonic() - self._path_sent >= PATH_PERIOD:
                self._path_sent = time.monotonic()
                self._pub["path"].publish(msgs.path(t, WORLD, *zip(*self._path)))
        if o.map_points is not None and o.map_to_world is not None:
            self._pub["map_points"].publish(msgs.pointcloud_xyz(t, WORLD, o.map_to_world.points(o.map_points)))
        self._pub["debug_image"].publish(msgs.image(t, self.cam_frame, debug_image(o.image, r, IMAGE_SCALE)))
        self._pub["camera_info"].publish(msgs.camera_info(t, self.cam_frame, self._small))

        def num(x):
            return None if math.isnan(x) else round(x, 4)
        self._pub["status"].publish(String(data=json.dumps({
            "t": t, "state": r.state.value, "map_id": r.map_id, "inliers": r.n_inliers, "source": f.source,
            "scale": num(f.scale), "scale_sigma": num(f.scale_sigma)})))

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
