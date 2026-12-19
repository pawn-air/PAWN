"""Dense depth from images with known poses: plane sweep multi-view stereo, OpenCV and numpy only.

For a reference image, every pixel gets the depth at which its neighbour images look most alike (Collins, "A
space-sweep approach to true multi-image matching", CVPR 1996; zero-mean normalised cross-correlation as in Gallup et
al., CVPR 2007): the neighbours are warped onto a set of fronto-parallel planes and compared in small windows. A depth
is kept only where the match is good, unique (no second depth nearly as good), textured and measurable (enough
parallax there: with forward flight there is none in the direction of motion). :func:`consistent` then keeps what
other reference images measured too.

Blank walls and shiny floors give no depth: there are holes, not guesses. Works offline from SLAM poses and images
(offline/densify.py)."""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose


@dataclass(frozen=True, eq=False)
class View:
    image: np.ndarray           # gray float32, undistorted, (H, W)
    T_world_cam: Pose


@dataclass(frozen=True, eq=False)
class DepthMap:
    depth: np.ndarray           # (H, W) m along the optical axis, NaN where unknown
    T_world_cam: Pose


class Undistorter:
    """Images of ``cam`` -> undistorted gray images of a pinhole camera ``scale`` times the size, matrix ``K``."""

    def __init__(self, cam: PinholeCamera, scale: float = 0.5) -> None:
        self.size = int(round(cam.width * scale)), int(round(cam.height * scale))
        self.K = cam.K.copy()
        self.K[:2] *= scale
        self._maps = cv2.initUndistortRectifyMap(cam.K, cam.D, None, self.K, self.size, cv2.CV_32FC1)

    def __call__(self, image: np.ndarray) -> np.ndarray:
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # shrinking: blur first, or the fine texture turns into noise
        small = cv2.GaussianBlur(image, (0, 0), 0.8)
        return cv2.remap(small, *self._maps, cv2.INTER_LINEAR).astype(np.float32)

    def colour(self, image: np.ndarray) -> np.ndarray:
        """The same view in colour (BGR), for drawing."""
        bgr = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        return cv2.remap(bgr, *self._maps, cv2.INTER_LINEAR)


def _box(x: np.ndarray, w: int) -> np.ndarray:
    return cv2.boxFilter(x, cv2.CV_32F, (w, w), borderType=cv2.BORDER_REFLECT)


def _motion(T: Pose, K: np.ndarray, rays: np.ndarray, d: np.ndarray | float) -> np.ndarray:
    """Pixels a point on ``rays`` (z = 1) at inverse depth ``d`` moves in the other camera per unit of inverse depth."""
    d = np.asarray(d)
    q = rays @ T.R.T + T.t * d[..., None]
    z = np.where(q[..., 2] > 1e-6, q[..., 2], np.nan)
    return np.hypot(K[0, 0] * (T.t[0] * z - T.t[2] * q[..., 0]), K[1, 1] * (T.t[1] * z - T.t[2] * q[..., 1])) / z ** 2


def plane_sweep(ref: View, others: list[View], K: np.ndarray, near: float = 0.7, far: float = 12.0,
                max_planes: int = 128, window: int = 9, min_score: float = 0.8, min_margin: float = 0.05,
                min_std: float = 4.0, max_rel_error: float = 0.05) -> np.ndarray:
    """(H, W) depth of ``ref``, NaN where it could not be measured. ``min_score``: correlation of the best depth;
    ``min_margin``: by how much it must beat other depths; ``min_std``: gray levels of contrast in the window;
    ``max_rel_error``: depth error that one pixel of matching error may cause."""
    h, w = ref.image.shape
    rows, cols = np.indices((h, w))
    rays = np.stack([(cols - K[0, 2]) / K[0, 0], (rows - K[1, 2]) / K[1, 1], np.ones((h, w))], axis=-1)
    to_other = [o.T_world_cam.inverse() @ ref.T_world_cam for o in others]
    # planes at even steps of inverse depth (even steps in pixels), about one pixel apart where the image moves most
    moves = max(np.nanpercentile(_motion(T, K, rays[::20, ::20], 2.0 / (near + far)), 95) for T in to_other)
    planes = int(np.clip(moves * (1 / near - 1 / far), 24, max_planes))
    inv = np.linspace(1 / far, 1 / near, planes)
    Kinv = np.linalg.inv(K)
    mean = _box(ref.image, window)
    std = np.sqrt(np.maximum(_box(ref.image ** 2, window) - mean ** 2, 0))
    score = np.zeros((planes, h, w), np.float32)
    seen = np.zeros((planes, h, w), np.uint8)
    for o, T in zip(others, to_other):
        for i, d in enumerate(inv):
            H = K @ (T.R + np.outer(T.t, [0.0, 0.0, d])) @ Kinv
            im = cv2.warpPerspective(o.image, H, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                     borderValue=float("nan"))
            inside = ~np.isnan(im)
            im = np.where(inside, im, 0.0).astype(np.float32)
            valid = cv2.erode(inside.astype(np.uint8), np.ones((window, window), np.uint8), borderValue=1)
            m = _box(im, window)
            s = np.sqrt(np.maximum(_box(im * im, window) - m * m, 0))
            ncc = (_box(ref.image * im, window) - mean * m) / np.maximum(std * s, 1e-3)
            score[i] += np.where(valid, ncc, 0.0)
            seen[i] += valid
    score = np.where(seen >= min(2, len(others)), score / np.maximum(seen, 1), -1.0)

    best = score.argmax(axis=0)
    top = score[best, rows, cols]
    rest = np.where(np.abs(np.arange(planes)[:, None, None] - best) <= 3, -1.0, score).max(axis=0)
    inner = (best > 0) & (best < planes - 1)
    a, c = score[np.maximum(best - 1, 0), rows, cols], score[np.minimum(best + 1, planes - 1), rows, cols]
    curve = a - 2 * top + c
    shift = np.where(curve < -1e-6, 0.5 * (a - c) / np.minimum(curve, -1e-6), 0.0)      # parabola through the peak
    d = inv[best] + np.clip(shift, -0.5, 0.5) * (inv[1] - inv[0])

    # how well the depth is measured: by the neighbour where the image moves most
    motion = np.fmax.reduce([_motion(T, K, rays, d) for T in to_other])
    ok = inner & (top > min_score) & (top - rest > min_margin) & (std > min_std) & (motion * d * max_rel_error > 1.0)
    return np.where(ok, 1.0 / d, np.nan)


def points(m: DepthMap, K: np.ndarray) -> np.ndarray:
    """(H, W, 3) world points, NaN where there is no depth."""
    h, w = m.depth.shape
    v, u = np.indices((h, w))
    cam = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((h, w))], -1) * m.depth[..., None]
    return cam @ m.T_world_cam.R.T + m.T_world_cam.t


def consistent(maps: list[DepthMap], K: np.ndarray, min_views: int = 3, rel_error: float = 0.03) -> list[DepthMap]:
    """The depth maps with only those depths that at least ``min_views`` other maps confirm (within ``rel_error``),
    each replaced by the mean of all that agree: matching errors point along the ray and differ from view to view."""
    out = []
    for i, m in enumerate(maps):
        p = points(m, K)
        back = m.T_world_cam.R[:, 2]                # moving a point along this ray by d changes o's depth by ~ d * cos
        total, n = m.depth.copy(), np.zeros(m.depth.shape, int)
        for j, o in enumerate(maps):
            cos = float(back @ o.T_world_cam.R[:, 2])
            if i == j or cos < 0.5:
                continue
            q = (p - o.T_world_cam.t) @ o.T_world_cam.R
            with np.errstate(invalid="ignore", divide="ignore"):
                z = q[..., 2]
                u, v = K[0, 0] * q[..., 0] / z + K[0, 2], K[1, 1] * q[..., 1] / z + K[1, 2]
                inside = (z > 0.1) & (u >= 0) & (v >= 0) & (u <= m.depth.shape[1] - 1) & (v <= m.depth.shape[0] - 1)
                uu, vv = (np.where(inside, np.round(x), 0).astype(int) for x in (u, v))
                diff = o.depth[vv, uu] - z
                agrees = inside & (np.abs(diff) < rel_error * z)
            total += np.where(agrees, m.depth + diff / cos, 0.0)
            n += agrees
        out.append(DepthMap(np.where(n >= min_views, total / (n + 1), np.nan), m.T_world_cam))
    return out
