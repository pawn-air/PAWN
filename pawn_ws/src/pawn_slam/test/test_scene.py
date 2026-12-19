import math

import numpy as np
import pytest

from pawn_slam.common.camera_model import PinholeCamera
from pawn_slam.common.transforms import R_BASE_OPTICAL, Pose, rot_from_rpy
from pawn_slam.synthetic.scene import Room, SyntheticSequence, forward_back, square

# integer principal point: the centre pixel's ray is exactly the optical axis
CAM = PinholeCamera(320, 240, [[300.0, 0, 160.0], [0, 300.0, 120.0], [0, 0, 1]], [0.01, -0.03, 0.001, -0.002, 0])
ROOM = Room(px_per_m=60)


def test_depth_to_far_wall_and_floor():
    looking_forward = Pose(R_BASE_OPTICAL, [0.0, 0.0, 1.0])          # optical axis along world +x
    _, depth = ROOM.render(CAM, looking_forward)
    assert depth[120, 160] == pytest.approx(ROOM.hi[0] - 0.0, abs=1e-4)
    looking_down = Pose(rot_from_rpy(0, math.pi / 2, 0) @ R_BASE_OPTICAL, [1.0, 0.5, 1.2])
    _, depth = ROOM.render(CAM, looking_down)
    assert depth[120, 160] == pytest.approx(1.2, abs=1e-4)


def test_every_pixel_lands_on_a_wall():
    T = Pose(rot_from_rpy(0.1, 0.2, 0.7) @ R_BASE_OPTICAL, [1.0, -0.5, 1.4])
    img, depth = ROOM.render(CAM, T)
    rng = np.random.default_rng(0)
    px = np.column_stack([rng.integers(0, 320, 200), rng.integers(0, 240, 200)]).astype(float)
    rays = CAM.unproject(px)                                          # unit rays, distortion included
    z = depth[px[:, 1].astype(int), px[:, 0].astype(int)]
    P = T.apply(rays * (z / rays[:, 2])[:, None])
    on_face = np.minimum(np.abs(P - ROOM.lo).min(1), np.abs(P - ROOM.hi).min(1))
    assert on_face.max() < 1e-6
    assert img.std() > 20                                             # textured, not flat


def test_deterministic_texture_and_outside_camera():
    T = Pose(R_BASE_OPTICAL, [0.0, 0.0, 1.0])
    a, _ = Room(px_per_m=60, seed=3).render(CAM, T)
    b, _ = Room(px_per_m=60, seed=3).render(CAM, T)
    c, _ = Room(px_per_m=60, seed=4).render(CAM, T)
    assert np.array_equal(a, b) and not np.array_equal(a, c)
    with pytest.raises(ValueError):
        ROOM.render(CAM, Pose(R_BASE_OPTICAL, [0.0, 0.0, 5.0]))


def test_trajectories():
    fb = forward_back(fps=10)
    assert np.allclose(fb[0][1].t, [0, 0, 1]) and max(p.t[0] for _, p in fb) == pytest.approx(3.0)
    sq = square(fps=10)
    end_heading = sq[-1][1].R @ [1, 0, 0]
    assert np.allclose(end_heading, [-1, 0, 0], atol=0.05)        # turned 180 deg
    seq = SyntheticSequence.make(CAM, "forward_back", fps=5, room=ROOM)
    t, img = next(iter(seq.frames()))
    assert t == 0.0 and img.shape == (240, 320)
    # camera 11.6 deg down and 37 mm ahead of base_link
    view = seq.T_world_cam(0).R @ [0, 0, 1]
    assert math.degrees(math.asin(-view[2])) == pytest.approx(11.6, abs=1.6)  # + the hover wobble
