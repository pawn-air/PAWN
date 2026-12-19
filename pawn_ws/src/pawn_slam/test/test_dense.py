"""Plane sweep stereo on the synthetic room, whose depth is known exactly."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from pawn_slam.common.camera_model import PinholeCamera  # noqa: E402
from pawn_slam.common.transforms import Pose, base_to_optical, rot_from_rpy  # noqa: E402
from pawn_slam.mapping.dense import DepthMap, Undistorter, View, consistent, plane_sweep, points  # noqa: E402
from pawn_slam.synthetic.scene import Room  # noqa: E402

CAM = PinholeCamera(480, 360, [[460.4, 0, 242.4], [0, 458.0, 174.1], [0, 0, 1]], [0.0043, -0.0183, 0.0003, -0.0031, 0],
                    "half")
MOUNT = base_to_optical(11.6, (0.037, 0.0, 0.0))


def test_depth_of_the_room_and_consistency():
    room, und = Room(px_per_m=80), Undistorter(CAM, 0.5)
    poses = [Pose(rot_from_rpy(0.01 * k, 0, 0.02 * k), [0.3 * k, 0.05 * k, 1.0]) @ MOUNT for k in range(6)]
    views = [View(und(room.render(CAM, T)[0]), T) for T in poses]
    maps = [DepthMap(plane_sweep(views[k], [v for j, v in enumerate(views) if 0 < abs(j - k) <= 2], und.K), poses[k])
            for k in (1, 2, 3, 4)]
    small = PinholeCamera(*und.size, und.K, np.zeros(5), "small")
    for m in consistent(maps, und.K, min_views=2):
        truth = room.render(small, m.T_world_cam)[1]
        ok = ~np.isnan(m.depth)
        e = np.abs(m.depth / truth - 1)[ok]
        assert ok.mean() > 0.1 and np.median(e) < 0.02 and (e > 0.1).mean() < 0.02
        p = points(m, und.K)[ok]
        assert np.abs(p[:, None, :] - [room.lo, room.hi]).min(axis=(1, 2)).max() < 0.6      # on the room's walls


def test_no_depth_without_texture_or_motion():
    blank = np.full((180, 240), 120.0, np.float32)
    K = np.array([[230.0, 0, 120], [0, 230, 90], [0, 0, 1]])
    T = [Pose(np.eye(3), [0.2 * k, 0, 0]) for k in range(3)]
    assert np.isnan(plane_sweep(View(blank, T[1]), [View(blank, T[0]), View(blank, T[2])], K)).all()
    img = cv2.GaussianBlur(np.random.default_rng(0).uniform(0, 255, (180, 240)).astype(np.float32), (0, 0), 1.5)
    still = [View(img, Pose(np.eye(3), [0.001 * k, 0, 0])) for k in range(3)]
    assert np.isnan(plane_sweep(still[1], [still[0], still[2]], K)).all()
