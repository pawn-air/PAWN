"""Reference monocular visual odometry: small, readable, OpenCV only. Not the production tracker.

It exists to exercise the whole offline pipeline (tracker interface, evaluation, visualisation) before ORB-SLAM3
is wired in, and as a sanity baseline. Classic keyframe VO, textbook steps (Hartley & Zisserman; the tracking
and keyframe logic follows the ORB-SLAM papers), no bundle adjustment, no loop closure, so it drifts:

1. ORB features; pixels -> undistorted normalised coordinates with the camera model.
2. Initialisation: match against a reference frame until enough points have parallax; essential matrix
   (RANSAC), relative pose, triangulation with cheirality / reprojection / parallax checks. The map frame is the
   reference camera; the scale is |t| = 1 between the two initial frames.
3. Tracking: predict the pose with a constant-velocity model, project every map point into the image and match
   it to the keypoints near its projection ("search by projection"); fall back to plain descriptor matching
   against the last keyframe when the prediction is off. PnP + RANSAC, Levenberg-Marquardt refinement, then a
   second, tighter projection search with the refined pose and a final refinement.
4. Keyframe when the inliers fall below a fraction of those at the last keyframe: triangulate the still unmatched
   features against the last few keyframes (the oldest first: most parallax for forward motion).
5. A pose is rejected (image reported LOST, map kept) when PnP fails or the camera would jump implausibly:
   further than ``max_step`` x the scene depth or by more than ``max_turn_deg`` since the last image. After
   ``max_fails`` rejected images in a row the map is dropped and the next image starts a new one (new map_id,
   new frame and scale).

On the synthetic room (tests) it tracks to a few tenths of a percent of the path. On real Tello flights it
follows the motion but its scale drifts (no bundle adjustment): that is ORB-SLAM3's job (phase 2.5).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose
from .base import Features, Landmarks, Tracker, TrackResult, TrackState

_POPCOUNT = np.array([bin(i).count("1") for i in range(256)], np.uint8)


def _hamming(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Row-wise Hamming distance of two (K, 32) uint8 descriptor arrays."""
    return _POPCOUNT[np.bitwise_xor(a, b)].sum(axis=1, dtype=np.int32)


def _neighbours(q: np.ndarray, p: np.ndarray, radius: float) -> np.ndarray:
    """All (i, j) with |q_i - p_j| < radius, via a grid of radius-sized cells (no N x M distance matrix)."""
    if not len(q) or not len(p):
        return np.empty((0, 2), int)
    lo = np.minimum(q.min(0), p.min(0))
    cp = np.floor((p - lo) / radius).astype(np.int64)
    cq = np.floor((q - lo) / radius).astype(np.int64)
    ncol = int(max(cp[:, 0].max(), cq[:, 0].max())) + 3
    cell_p = (cp[:, 1] + 1) * ncol + (cp[:, 0] + 1)
    order = np.argsort(cell_p, kind="stable")
    sorted_cells = cell_p[order]
    qi_all, pj_all = [], []
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            c = (cq[:, 1] + 1 + dy) * ncol + (cq[:, 0] + 1 + dx)
            start = np.searchsorted(sorted_cells, c, side="left")
            n = np.searchsorted(sorted_cells, c, side="right") - start
            if not n.any():
                continue
            qi = np.repeat(np.arange(len(q)), n)
            offs = np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)
            qi_all.append(qi)
            pj_all.append(order[np.repeat(start, n) + offs])
    if not qi_all:
        return np.empty((0, 2), int)
    qi, pj = np.concatenate(qi_all), np.concatenate(pj_all)
    near = ((q[qi] - p[pj]) ** 2).sum(1) < radius * radius
    return np.stack([qi[near], pj[near]], 1)


@dataclass
class _Frame:
    pix: np.ndarray            # (N, 2) pixels
    xn: np.ndarray             # (N, 2) undistorted normalised coordinates
    des: np.ndarray            # (N, 32) ORB descriptors
    mp: np.ndarray             # (N,) map point index per feature, -1 = none
    T_cw: Pose | None = None   # map -> camera


def _triangulate(T0: Pose, T1: Pose, x0: np.ndarray, x1: np.ndarray) -> np.ndarray:
    if len(x0) == 0:
        return np.empty((0, 3))
    P0 = np.hstack([T0.R, T0.t[:, None]])
    P1 = np.hstack([T1.R, T1.t[:, None]])
    # OpenCV 4.6 wants contiguous 2xN matrices
    X = cv2.triangulatePoints(P0, P1, np.ascontiguousarray(x0.T, float), np.ascontiguousarray(x1.T, float))
    return (X[:3] / X[3]).T


def _check_points(T0: Pose, T1: Pose, X: np.ndarray, x0: np.ndarray, x1: np.ndarray, max_err: float,
                  min_parallax: float) -> np.ndarray:
    """Mask of triangulated points in front of both cameras, reprojecting within max_err, with parallax."""
    ok = np.ones(len(X), bool)
    for T, x in ((T0, x0), (T1, x1)):
        Xc = X @ T.R.T + T.t
        z = Xc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            e = np.linalg.norm(Xc[:, :2] / z[:, None] - x, axis=1)
        ok &= (z > 0) & (e < max_err)
    r0, r1 = X - T0.inverse().t, X - T1.inverse().t
    with np.errstate(divide="ignore", invalid="ignore"):
        cosang = np.sum(r0 * r1, 1) / (np.linalg.norm(r0, axis=1) * np.linalg.norm(r1, axis=1))
    return ok & (np.arccos(np.clip(np.nan_to_num(cosang, nan=1.0), -1, 1)) > min_parallax)


class ReferenceVO(Tracker):
    name = "reference_vo"

    def __init__(self, cam: PinholeCamera, n_features: int = 1500, ratio: float = 0.8,
                 min_parallax_deg: float = 1.0, min_init_points: int = 80, min_inliers: int = 30,
                 keyframe_fraction: float = 0.7, max_reproj_px: float = 2.0, search_radius_px: float = 20.0,
                 n_keyframes: int = 3, max_fails: int = 5, max_step: float = 0.3, max_turn_deg: float = 30.0) -> None:
        self.cam = cam
        self.orb = cv2.ORB_create(nfeatures=n_features, scaleFactor=1.2, nlevels=8, fastThreshold=12)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.ratio = ratio
        self.min_parallax = math.radians(min_parallax_deg)
        self.min_init_points = min_init_points
        self.min_inliers = min_inliers
        self.keyframe_fraction = keyframe_fraction
        self.px = 1.0 / cam.fx                      # one pixel in normalised units
        self.max_err = max_reproj_px * self.px
        self.radius = search_radius_px
        self.n_keyframes = n_keyframes
        self.max_fails = max_fails
        self.max_step = max_step
        self.max_turn = math.radians(max_turn_deg)
        self._maps = 0
        self.map_id = -1
        self.reset()

    # ---------------------------------------------------------------- interface
    def reset(self) -> None:
        self.state = TrackState.INITIALIZING
        self._ref: _Frame | None = None
        self._kfs: deque[_Frame] = deque(maxlen=self.n_keyframes)
        self._T_cw: Pose | None = None
        self._last = _Frame(np.empty((0, 2)), np.empty((0, 2)), np.empty((0, 32), np.uint8), np.empty(0, int))
        self._T_cw_prev: Pose | None = None
        self._kf_inliers = 0
        self._fails = 0
        self._scene_depth = 1.0
        self._points = np.empty((0, 3))
        self._pdes = np.empty((0, 32), np.uint8)
        self._pobs = np.empty(0, int)               # images that tracked the point (there are few keyframes)

    def landmarks(self) -> tuple[Landmarks, None]:
        return Landmarks(self._points.copy(), self._pdes.copy(), self._pobs.copy()), None

    def features(self) -> Features:
        return Features(self._last.xn, self._last.des)

    def track(self, t: float, image: np.ndarray) -> TrackResult:
        if self.state is TrackState.LOST:
            self.reset()
        f = self._last = self._features(image)
        if self.state is TrackState.INITIALIZING:
            if self._ref is None or len(f.des) < self.min_init_points:
                self._ref = f
                return TrackResult(t, TrackState.INITIALIZING, None, self.map_id)
            if not self._initialize(f):
                return TrackResult(t, TrackState.INITIALIZING, None, self.map_id)
            inl = np.flatnonzero(f.mp >= 0)
            return TrackResult(t, TrackState.OK, f.T_cw.inverse(), self.map_id, True, len(inl), f.pix[inl])

        res = self._track(f)
        if res is not None and not self._plausible(res[0]):
            res = None
        if res is None:
            self._fails += 1
            if self._fails > self.max_fails:
                self.state = TrackState.LOST       # the next image starts a new map
            else:
                self._T_cw_prev = self._T_cw       # predict "no motion" from the last good pose
                f.mp[:] = -1
            return TrackResult(t, TrackState.LOST, None, self.map_id)
        self._fails = 0
        T_cw, n_inl = res
        self._T_cw_prev, self._T_cw = self._T_cw, T_cw
        inl = np.flatnonzero(f.mp >= 0)           # before the keyframe step adds new points
        new_kf = n_inl < self.keyframe_fraction * self._kf_inliers
        if new_kf:
            self._make_keyframe(f, T_cw, n_inl)
        return TrackResult(t, TrackState.OK, T_cw.inverse(), self.map_id, new_kf, n_inl, f.pix[inl])

    def finish(self, results: list[TrackResult]) -> tuple[list[TrackResult], dict[int, Landmarks]]:
        """Poses unchanged. Only the last map's points: earlier maps are forgotten when they are lost."""
        return results, {self.map_id: self.landmarks()[0]} if len(self._points) else {}

    # ---------------------------------------------------------------- features
    def _features(self, image: np.ndarray) -> _Frame:
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kps, des = self.orb.detectAndCompute(gray, None)
        if des is None or not kps:
            return _Frame(np.empty((0, 2)), np.empty((0, 2)), np.empty((0, 32), np.uint8), np.empty(0, int))
        pix = np.array([k.pt for k in kps], float)
        xd = (pix - [self.cam.cx, self.cam.cy]) / [self.cam.fx, self.cam.fy]
        return _Frame(pix, self.cam.undistort(xd), des, np.full(len(kps), -1))

    def _match(self, des_a: np.ndarray, des_b: np.ndarray) -> np.ndarray:
        """(K, 2) index pairs a -> b: ratio test, one match per b (the closest)."""
        if len(des_a) < 2 or len(des_b) < 2:
            return np.empty((0, 2), int)
        best: dict[int, tuple[float, int]] = {}
        for pair in self.matcher.knnMatch(des_a, des_b, k=2):
            if len(pair) < 2:
                continue
            m, n = pair
            if m.distance < self.ratio * n.distance and m.distance < 64:
                if m.trainIdx not in best or m.distance < best[m.trainIdx][0]:
                    best[m.trainIdx] = (m.distance, m.queryIdx)
        return np.array([(q, tr) for tr, (_, q) in best.items()], int).reshape(-1, 2)

    def _search_by_projection(self, f: _Frame, T_cw: Pose, radius: float, max_dist: int = 64) -> np.ndarray:
        """(K, 2) pairs (map point, feature): each visible map point against the keypoints near its projection."""
        if not len(self._points) or not len(f.pix):
            return np.empty((0, 2), int)
        Xc = self._points @ T_cw.R.T + T_cw.t
        uv = self.cam.project(Xc)
        vis = np.flatnonzero(~np.isnan(uv[:, 0]) & self.cam.in_image(np.nan_to_num(uv, nan=-1.0)))
        pairs = _neighbours(uv[vis], f.pix, radius)
        if not len(pairs):
            return np.empty((0, 2), int)
        pairs[:, 0] = vis[pairs[:, 0]]
        ham = _hamming(self._pdes[pairs[:, 0]], f.des[pairs[:, 1]])
        order = np.lexsort((ham, pairs[:, 0]))
        pairs, ham = pairs[order], ham[order]
        first = np.r_[True, pairs[1:, 0] != pairs[:-1, 0]]
        idx = np.flatnonzero(first)
        best_ham = ham[idx]
        # second-best distance per map point (inf if it had a single candidate)
        nxt = idx + 1
        has2 = (nxt < len(pairs)) & ~np.r_[first[1:], True][idx]
        second = np.full(len(idx), np.inf)
        second[has2] = ham[nxt[has2]]
        keep = (best_ham <= max_dist) & (best_ham < 0.9 * second)
        cand = pairs[idx[keep]]
        cand_ham = best_ham[keep]
        if not len(cand):
            return np.empty((0, 2), int)
        # one map point per feature: the closest descriptor wins
        order = np.lexsort((cand_ham, cand[:, 1]))
        cand = cand[order]
        uniq = np.r_[True, cand[1:, 1] != cand[:-1, 1]]
        return cand[uniq]

    # ------------------------------------------------------------------- steps
    def _initialize(self, f: _Frame) -> bool:
        ref = self._ref
        m = self._match(ref.des, f.des)
        if len(m) < self.min_init_points:
            if len(m) < self.min_init_points // 2:
                self._ref = f                  # the reference is out of view: start over from here
            return False
        x0, x1 = ref.xn[m[:, 0]], f.xn[m[:, 1]]
        E, mask = cv2.findEssentialMat(x0, x1, np.eye(3), cv2.RANSAC, 0.999, self.px)
        if E is None or E.shape[0] < 3:
            return False
        _, R, tv, mask = cv2.recoverPose(E[:3], x0, x1, np.eye(3), mask=mask)
        inl = np.flatnonzero(mask.ravel() > 0)
        T0, T1 = Pose.identity(), Pose(R, tv.ravel())
        X = _triangulate(T0, T1, x0[inl], x1[inl])
        good = _check_points(T0, T1, X, x0[inl], x1[inl], self.max_err, self.min_parallax)
        if good.sum() < self.min_init_points:
            return False
        ids = np.arange(good.sum())
        self._points = X[good]
        self._pdes = f.des[m[inl][good][:, 1]].copy()
        self._pobs = np.full(len(ids), 2)
        ref.mp[:] = -1
        f.mp[:] = -1
        ref.mp[m[inl][good][:, 0]] = ids
        f.mp[m[inl][good][:, 1]] = ids
        ref.T_cw, f.T_cw = T0, T1
        self._kfs.clear()
        self._kfs.extend([ref, f])
        self._kf_inliers = int(good.sum())
        self._T_cw_prev, self._T_cw = T0, T1
        self._fails = 0
        self._update_scene_depth(f)
        self.state = TrackState.OK
        self.map_id = self._maps
        self._maps += 1
        return True

    def _plausible(self, T_cw: Pose) -> bool:
        """Reject jumps no flying drone makes between two images (wrong PnP solutions)."""
        step = np.linalg.norm(T_cw.inverse().t - self._T_cw.inverse().t)
        dR = T_cw.R @ self._T_cw.R.T
        turn = math.acos(min(1.0, max(-1.0, (np.trace(dR) - 1) / 2)))
        k = 1 + self._fails                    # allow more after skipped images
        return step < k * self.max_step * self._scene_depth and turn < k * self.max_turn

    def _pnp(self, mp_idx: np.ndarray, f_idx: np.ndarray, T_guess: Pose) -> tuple[Pose, np.ndarray] | None:
        if len(mp_idx) < self.min_inliers:
            return None
        obj, img = self._points[mp_idx], f_idx
        rvec0, _ = cv2.Rodrigues(T_guess.R)
        tvec0 = T_guess.t.reshape(3, 1).copy()
        ok, rvec, tvec, inl = cv2.solvePnPRansac(obj, img, np.eye(3), None, rvec0, tvec0, useExtrinsicGuess=True,
                                                 iterationsCount=200, reprojectionError=2 * self.px,
                                                 confidence=0.999)
        if not ok or inl is None or len(inl) < self.min_inliers:
            return None
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], np.eye(3), None, rvec, tvec)
        return Pose(cv2.Rodrigues(rvec)[0], tvec.ravel()), inl

    def _track(self, f: _Frame) -> tuple[Pose, int] | None:
        # constant velocity: the motion from the previous to the last image repeats
        T_pred = (self._T_cw @ self._T_cw_prev.inverse()) @ self._T_cw
        pairs = self._search_by_projection(f, T_pred, self.radius)
        res = None
        if len(pairs) >= 3 * self.min_inliers:
            res = self._pnp(pairs[:, 0], f.xn[pairs[:, 1]], T_pred)
        if res is None:                        # prediction off (sudden motion): plain matching to the keyframe
            kf = self._kfs[-1]
            has = np.flatnonzero(kf.mp >= 0)
            m = self._match(kf.des[has], f.des)
            pairs = np.stack([kf.mp[has[m[:, 0]]], m[:, 1]], 1) if len(m) else np.empty((0, 2), int)
            res = self._pnp(pairs[:, 0], f.xn[pairs[:, 1]], self._T_cw)
            if res is None:
                return None
        T_cw, _ = res
        # refine: tighter search with the estimated pose, then one more PnP on everything found
        pairs = self._search_by_projection(f, T_cw, 6.0)
        res = self._pnp(pairs[:, 0], f.xn[pairs[:, 1]], T_cw)
        if res is None:
            return None
        T_cw, inl = res
        f.mp[pairs[inl, 1]] = pairs[inl, 0]
        self._pobs[pairs[inl, 0]] += 1
        self._pdes[pairs[inl, 0]] = f.des[pairs[inl, 1]]      # keep the newest appearance of each point
        return T_cw, len(inl)

    def _make_keyframe(self, f: _Frame, T_cw: Pose, n_inl: int) -> None:
        f.T_cw = T_cw
        for kf in list(self._kfs):             # oldest first: the widest baseline
            free_kf, free_f = np.flatnonzero(kf.mp < 0), np.flatnonzero(f.mp < 0)
            m = self._match(kf.des[free_kf], f.des[free_f])
            if not len(m):
                continue
            a, b = free_kf[m[:, 0]], free_f[m[:, 1]]
            X = _triangulate(kf.T_cw, T_cw, kf.xn[a], f.xn[b])
            good = _check_points(kf.T_cw, T_cw, X, kf.xn[a], f.xn[b], self.max_err, self.min_parallax)
            ids = len(self._points) + np.arange(good.sum())
            self._points = np.vstack([self._points, X[good]])
            self._pdes = np.vstack([self._pdes, f.des[b[good]]])
            self._pobs = np.append(self._pobs, np.full(len(ids), 2))
            kf.mp[a[good]] = ids
            f.mp[b[good]] = ids
        self._kfs.append(f)
        self._kf_inliers = int(np.sum(f.mp >= 0))
        self._update_scene_depth(f)

    def _update_scene_depth(self, kf: _Frame) -> None:
        ids = kf.mp[kf.mp >= 0]
        if len(ids):
            z = (self._points[ids] @ kf.T_cw.R.T + kf.T_cw.t)[:, 2]
            z = z[z > 0]
            if len(z):
                self._scene_depth = float(np.median(z))
