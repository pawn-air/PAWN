"""Where is one drone's world in another's? From places both drones saw.

1. :func:`locate`: a keyframe of drone B against the map points of drone A. ORB descriptors are matched, then
   PnP + RANSAC gives B's camera in A's world from the 3D points of A alone (the relocalisation step of ORB-SLAM
   and of CCM-SLAM's map matching, Schmuck & Chli, J. Field Robotics 2019). Only A's points and B's pixels enter, so
   B's own (noisy) triangulation plays no part.
2. :func:`see_same_place`: B knows the same camera in its own world; together that is one sample of B's world in A's.
   Both worlds have z up, so only a yaw and a translation differ (4 DoF, as in VINS-Mono's pose graph, Qin et al.,
   T-RO 2018), and the scale: both are metric, but each only to several percent. The matched points tell it: their
   distance from the camera in A's map over that in B's. A sample that needs a tilt is a wrong match: gravity checks
   it for free.
3. :func:`align`: the largest group of samples that agree, at least ``min_samples`` of them.

Two drones whose views never overlap cannot be aligned; nothing is guessed then."""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from ..common.align import Sim3
from ..common.transforms import Pose, rot_from_rpy
from ..tracking.base import Features, Landmarks

MIN_OBS = 3                 # keyframes that must have seen a map point


@dataclass(frozen=True, eq=False)
class Sample:
    """One camera position known in both worlds."""
    p_a: np.ndarray
    p_b: np.ndarray
    yaw: float              # rad, rotation about z from B's world to A's
    n_inliers: int
    scale: float = math.nan     # length in A's world / length in B's; NaN if too few points are in both maps

    def swapped(self) -> Sample:
        return Sample(self.p_b, self.p_a, -self.yaw, self.n_inliers, 1.0 / self.scale)


@dataclass(frozen=True, eq=False)
class Alignment:
    a_b: Sim3               # B's world -> A's: scale, yaw, translation
    n: int                  # samples in agreement
    n_total: int
    rms: float              # m, their position error
    centre_b: np.ndarray    # median camera position of the samples in B's world


def match(features: Features, points: Landmarks, max_distance: int = 64, ratio: float = 0.8,
          same_place: float = 0.5) -> np.ndarray:
    """(K, 2) pairs (feature, point). Ratio test against the next best point that is further than ``same_place`` m
    from the best one: the same corner may be in the map twice (two maps of one place)."""
    if not len(features) or len(points) < 5:
        return np.empty((0, 2), int)
    dist, idx = cv2.batchDistance(features.des, points.des, cv2.CV_32S, normType=cv2.NORM_HAMMING, K=5)
    best = points.xyz[idx[:, 0]]
    other = np.linalg.norm(points.xyz[idx] - best[:, None], axis=2) > same_place
    second = np.where(other, dist, np.iinfo(np.int32).max).min(axis=1)
    ok = np.flatnonzero((dist[:, 0] < max_distance) & (dist[:, 0] < ratio * second))
    order = ok[np.lexsort((dist[ok, 0], idx[ok, 0]))]           # one feature per point: the closest
    _, first = np.unique(idx[order, 0], return_index=True)
    keep = order[first]
    return np.stack([keep, idx[keep, 0]], axis=1)


def locate(features: Features, points: Landmarks, min_inliers: int = 30, min_fraction: float = 0.3,
           max_error: float = 0.005) -> tuple[Pose, int] | None:
    """(T_world_cam, inliers) of an image in the world of ``points``, or None if it does not show that place.
    ``max_error``: reprojection error in normalised coordinates (0.005 is about 4.5 pixels of the Tello's image)."""
    m = match(features, points)
    if len(m) < min_inliers:
        return None
    X, x = points.xyz[m[:, 1]], features.xn[m[:, 0]]
    ok, rvec, tvec, inl = cv2.solvePnPRansac(X, x, np.eye(3), None, iterationsCount=1000, reprojectionError=max_error,
                                             confidence=0.999, flags=cv2.SOLVEPNP_AP3P)
    if not ok or inl is None or len(inl) < max(min_inliers, min_fraction * len(m)):
        return None
    inl = inl.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(X[inl], x[inl], np.eye(3), None, rvec, tvec)
    T = Pose(cv2.Rodrigues(rvec)[0], tvec.ravel()).inverse()
    return (T, len(inl)) if np.all(np.isfinite(T.matrix)) else None


def _relative_scale(T_a_cam: Pose, points_a: Landmarks, T_b_cam: Pose, points_b: Landmarks,
                    min_points: int = 15, max_error: float = 0.01) -> float:
    """Median of (depth in A's map) / (depth in B's map) over the points that are in both, seen from one camera."""
    def visible(T: Pose, p: Landmarks) -> tuple[Landmarks, np.ndarray]:
        x = (p.xyz - T.t) @ T.R
        z = np.where(x[:, 2] > 1e-6, x[:, 2], np.nan)
        ok = np.abs(x[:, :2] / z[:, None]).max(axis=1) < 0.6           # a little more than the Tello's image
        return Landmarks(p.xyz[ok], p.des[ok], p.n_obs[ok]), np.column_stack([x[ok, :2] / z[ok, None], z[ok]])

    a, xa = visible(T_a_cam, points_a)
    b, xb = visible(T_b_cam, points_b)
    m = match(Features(xb[:, :2], b.des), a)
    if not len(m):
        return math.nan
    xb, xa = xb[m[:, 0]], xa[m[:, 1]]
    same = np.abs(xa[:, :2] - xb[:, :2]).max(axis=1) < max_error       # and in the same direction
    return float(np.median(xa[same, 2] / xb[same, 2])) if same.sum() >= min_points else math.nan


def see_same_place(points_a: Landmarks, features_b: Features, T_b_cam: Pose, points_b: Landmarks | None = None,
                   max_tilt_deg: float = 8.0, **kw) -> Sample | None:
    """A keyframe of drone B (its camera pose in B's world) against drone A's map points in A's world.
    ``points_b``: B's own map points, to compare the scales."""
    found = locate(features_b, points_a, **kw)
    if found is None:
        return None
    T_a_cam, n = found
    R = T_a_cam.R @ T_b_cam.R.T
    if math.degrees(math.acos(min(1.0, max(-1.0, R[2, 2])))) > max_tilt_deg:
        return None
    scale = math.nan if points_b is None else _relative_scale(T_a_cam, points_a, T_b_cam, points_b)
    return Sample(T_a_cam.t, T_b_cam.t, math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]), n, scale)


def align(samples: list[Sample], min_samples: int = 3, max_distance: float = 0.5,
          max_yaw_deg: float = 10.0) -> Alignment | None:
    """The transform most samples agree on (within ``max_distance`` m and ``max_yaw_deg``), refitted to those."""
    n = len(samples)
    if n < min_samples:
        return None
    a, b = np.array([s.p_a for s in samples]), np.array([s.p_b for s in samples])
    yaw = np.array([s.yaw for s in samples])
    scales = np.array([s.scale for s in samples])
    s = float(np.nanmedian(scales)) if np.any(~np.isnan(scales)) else 1.0
    b = s * b

    def agree(y: float, t: np.ndarray) -> np.ndarray:
        dy = np.abs((yaw - y + math.pi) % (2 * math.pi) - math.pi)
        return (dy < math.radians(max_yaw_deg)) & (
            np.linalg.norm(b @ rot_from_rpy(0, 0, y).T + t - a, axis=1) < max_distance)

    def fit(m: np.ndarray) -> tuple[float, np.ndarray]:
        y = math.atan2(np.sin(yaw[m]).sum(), np.cos(yaw[m]).sum())
        return y, np.median(a[m] - b[m] @ rot_from_rpy(0, 0, y).T, axis=0)

    best = max((agree(*fit(np.arange(n) == i)) for i in range(n)), key=np.sum)
    for _ in range(3):
        y, t = fit(best)
        best = agree(y, t)
        if best.sum() < min_samples:
            return None
    e = b[best] @ rot_from_rpy(0, 0, y).T + t - a[best]
    return Alignment(Sim3(s, rot_from_rpy(0, 0, y), t), int(best.sum()), n,
                     float(np.sqrt(np.mean(np.sum(e ** 2, 1)))), np.median(b[best], axis=0) / s)
