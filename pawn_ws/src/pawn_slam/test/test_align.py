import numpy as np
import pytest

from pawn_slam.common.align import ate, umeyama
from pawn_slam.common.transforms import rot_from_rpy

RNG = np.random.default_rng(4)


def test_recovers_similarity():
    src = RNG.normal(size=(50, 3))
    R = rot_from_rpy(0.3, -0.7, 2.0)
    dst = 2.5 * src @ R.T + [1.0, -2.0, 0.5]
    s, R_est, t = umeyama(src, dst)
    assert s == pytest.approx(2.5) and np.allclose(R_est, R) and np.allclose(t, [1.0, -2.0, 0.5])
    e = ate(src, dst)
    assert e.rmse < 1e-9 and np.allclose(e.aligned, dst)


def test_rigid_fit_keeps_scale_one():
    src = RNG.normal(size=(30, 3))
    dst = 3.0 * src
    s, _, _ = umeyama(src, dst, with_scale=False)
    assert s == 1.0
    assert ate(src, dst, with_scale=False).rmse > 0.5


def test_planar_points_no_reflection():
    # all points in a plane: the SVD can return a reflection, Umeyama's sign fix must keep det(R) = +1
    src = np.column_stack([RNG.normal(size=(20, 2)), np.zeros(20)])
    R = rot_from_rpy(0.0, 0.0, 1.0)
    s, R_est, _ = umeyama(src, src @ R.T)
    assert np.linalg.det(R_est) == pytest.approx(1.0) and np.allclose(R_est, R)


def test_noise_gives_matching_rmse():
    src = RNG.normal(size=(2000, 3))
    noise = RNG.normal(scale=0.01, size=src.shape)
    e = ate(src, src + noise)
    assert e.rmse == pytest.approx(0.01 * np.sqrt(3), rel=0.1)


def test_bad_input():
    with pytest.raises(ValueError):
        umeyama(np.zeros((2, 3)), np.zeros((2, 3)))
    with pytest.raises(ValueError):
        umeyama(np.zeros((5, 3)), np.zeros((5, 3)))
