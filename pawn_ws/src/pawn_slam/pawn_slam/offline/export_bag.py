"""A tracking run as a ROS 2 bag (MCAP): replay it into RViz2 with ``ros2 bag play``, or open the .mcap in Rerun.

Everything is in the reference's ``world`` frame. Each map is first Sim(3)-aligned to the reference, as in track.png,
because a monocular tracker's own frame and scale are arbitrary. Maps that could not be aligned are left out.
Topics, with ``ns`` the ROS namespace (default drone_1, as the live nodes):

    /tf                       world -> ns/base_link (tracker, aligned); ns/base_link -> ns/camera_optical_frame (mount)
    /ns/slam/pose             PoseStamped  base_link in world (tracker, aligned)
    /ns/slam/path             Path         the current map's poses so far
    /ns/slam/map_points       PointCloud2  the current map's points, at each keyframe
    /ns/slam/debug_image      Image        bgr8: tracked keypoints and state drawn (track.debug_image); with
                                           jpeg=True instead CompressedImage on /ns/slam/debug_image/compressed
    /ns/slam/camera_info      CameraInfo   for debug_image (scaled to its size)
    /ns/reference/pose        PoseStamped  base_link in world (ground truth, or the telemetry track)
    /ns/reference/path        Path

Raw images are most of a bag (about 5 MB per second of flight at half size) but RViz shows them as they are; JPEG
is about ten times smaller and Rerun reads it directly, while RViz then needs the compressed_image_transport plugin.

The mount goes into /tf with every pose (not /tf_static): ``ros2 bag play`` republishes with volatile QoS, which
RViz's transient-local /tf_static subscription would not match.
"""
from __future__ import annotations

import shutil
from pathlib import Path
from typing import Callable

import cv2
import numpy as np

from ..common.align import Sim3
from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose
from ..ros import msgs
from ..ros.bag import BagWriter
from ..tracking.base import TrackResult, TrackState

WORLD = "world"


def write_track_bag(path: str | Path, results: list[TrackResult], images: list[bytes | None],
                    sims: dict[int, Sim3], ref_base: Callable[[float], Pose | None], mount: Pose,
                    image_cam: PinholeCamera, clouds: dict[int, np.ndarray], ns: str, jpeg: bool = False) -> int:
    """Writes the bag folder ``path`` (replaced if it is an earlier bag) and returns the number of messages.

    ``images[i]`` is the JPEG debug image of ``results[i]``, ``image_cam`` its camera;
    ``clouds[i]`` the map points (map frame) after ``results[i]``; ``ref_base(t)`` the reference T_world_base;
    ``mount`` is T_base_cam.
    """
    path = Path(path)
    if path.exists():
        if not (path / "metadata.yaml").exists():
            raise FileExistsError(f"{path} exists and is not a bag")
        shutil.rmtree(path)
    base, cam_frame = f"{ns}/base_link", f"{ns}/camera_optical_frame"
    mount_inv = mount.inverse()
    ref_hist: list[tuple[float, Pose]] = []
    slam_hist: list[tuple[float, Pose]] = []
    cur_map = None

    with BagWriter(path) as w:
        for i, r in enumerate(results):
            t = r.t
            ref = ref_base(t)
            if ref is not None:
                ref_hist.append((t, ref))
                w.write(f"/{ns}/reference/pose", msgs.pose_stamped(t, WORLD, ref), t)
                w.write(f"/{ns}/reference/path", msgs.path(t, WORLD, *zip(*ref_hist)), t)

            sim = sims.get(r.map_id)
            if sim is not None and r.state is TrackState.OK and r.T_map_cam is not None:
                if r.map_id != cur_map:
                    cur_map, slam_hist = r.map_id, []
                T_wb = sim.pose(r.T_map_cam) @ mount_inv
                slam_hist.append((t, T_wb))
                w.write("/tf", msgs.tf_message([msgs.transform(t, WORLD, base, T_wb),
                                                msgs.transform(t, base, cam_frame, mount)]), t)
                w.write(f"/{ns}/slam/pose", msgs.pose_stamped(t, WORLD, T_wb), t)
                w.write(f"/{ns}/slam/path", msgs.path(t, WORLD, *zip(*slam_hist)), t)
            if sim is not None and i in clouds:
                w.write(f"/{ns}/slam/map_points", msgs.pointcloud_xyz(t, WORLD, sim.points(clouds[i])), t)

            if i < len(images) and images[i] is not None:
                if jpeg:
                    w.write(f"/{ns}/slam/debug_image/compressed", msgs.compressed_image(t, cam_frame, images[i]), t)
                else:
                    img = cv2.imdecode(np.frombuffer(images[i], np.uint8), cv2.IMREAD_COLOR)
                    w.write(f"/{ns}/slam/debug_image", msgs.image(t, cam_frame, img), t)
                w.write(f"/{ns}/slam/camera_info", msgs.camera_info(t, cam_frame, image_cam), t)
        return w.count
