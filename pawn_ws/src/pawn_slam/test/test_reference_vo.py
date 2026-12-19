import cv2
import numpy as np
import pytest

from pawn_slam.common.align import ate
from pawn_slam.common.camera_model import PinholeCamera
from pawn_slam.synthetic.scene import Room, SyntheticSequence
from pawn_slam.tracking.base import TrackState, run, segments
from pawn_slam.tracking.reference_vo import ReferenceVO, _hamming, _neighbours

# the Tello 1 calibration at half resolution keeps the test fast
CAM = PinholeCamera(480, 360, [[460.4, 0, 242.4], [0, 458.0, 174.1], [0, 0, 1]], [0.0043, -0.0183, 0.0003, -0.0031, 0])


@pytest.fixture(scope="module")
def forward_back():
    seq = SyntheticSequence.make(CAM, "forward_back", fps=10, room=Room(px_per_m=80))
    return seq, list(seq.frames())


def test_tracks_forward_back(forward_back):
    seq, frames = forward_back
    vo = ReferenceVO(CAM, n_features=1000)
    res = run(vo, frames)
    states = [r.state for r in res]
    assert states[0] is TrackState.INITIALIZING and res[0].T_map_cam is None
    assert states.count(TrackState.OK) >= 0.9 * len(res)
    segs = segments(res)
    assert len(segs) == 1
    ts, ps = segs[0]
    gt = {round(t, 6): seq.T_world_cam(i).t for i, (t, _) in enumerate(seq.trajectory)}
    ref = np.array([gt[round(t, 6)] for t in ts])
    e = ate(np.array([p.t for p in ps]), ref)
    path = np.linalg.norm(np.diff(ref, axis=0), axis=1).sum()
    assert path > 5.0
    assert e.rmse < 0.02 * path                       # measured ~0.8 %
    assert len(vo.map_points()) > 500
    ok = [r for r in res if r.state is TrackState.OK]
    assert all(r.keypoints.shape == (r.n_inliers, 2) for r in ok[1:])


def test_bad_image_is_skipped_not_a_new_map(forward_back):
    _, frames = forward_back
    vo = ReferenceVO(CAM, n_features=1000)
    res = run(vo, frames[:40])
    assert res[-1].state is TrackState.OK
    noise = np.random.default_rng(0).integers(0, 256, frames[0][1].shape, dtype=np.uint8)
    bad = vo.track(frames[39][0] + 0.05, noise)
    assert bad.state is TrackState.LOST and bad.T_map_cam is None
    after = run(vo, frames[40:50])
    assert all(r.state is TrackState.OK for r in after) and {r.map_id for r in after} == {res[-1].map_id}


def test_reset_starts_a_new_map(forward_back):
    _, frames = forward_back
    vo = ReferenceVO(CAM, n_features=1000)
    first = run(vo, frames[:30])
    vo.reset()
    assert vo.state is TrackState.INITIALIZING and len(vo.map_points()) == 0
    second = run(vo, frames[30:70])
    ids = {r.map_id for r in second if r.state is TrackState.OK}
    assert ids and min(ids) > max(r.map_id for r in first)


def test_grid_neighbours_match_brute_force():
    rng = np.random.default_rng(1)
    q, p = rng.uniform(0, 500, (300, 2)), rng.uniform(0, 400, (700, 2))
    got = {tuple(x) for x in _neighbours(q, p, 15.0)}
    d2 = ((q[:, None] - p[None]) ** 2).sum(-1)
    assert got == {tuple(x) for x in np.argwhere(d2 < 225)}
    assert len(_neighbours(q[:0], p, 15.0)) == 0


def test_hamming_matches_opencv():
    rng = np.random.default_rng(2)
    a, b = rng.integers(0, 256, (20, 32), dtype=np.uint8), rng.integers(0, 256, (20, 32), dtype=np.uint8)
    assert list(_hamming(a, b)) == [int(cv2.norm(x, y, cv2.NORM_HAMMING)) for x, y in zip(a, b)]
