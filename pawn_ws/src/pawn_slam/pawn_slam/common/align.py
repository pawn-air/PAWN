"""Trajectory alignment: Umeyama similarity (Sim(3)) / rigid (SE(3)) fit and absolute trajectory error.

A monocular tracker's trajectory lives in its own frame with an arbitrary scale. To compare it with a reference
(ground truth, telemetry track) find s, R, t minimising sum |dst_i - (s R src_i + t)|^2 over time-associated
positions (Umeyama, "Least-squares estimation of transformation parameters between two point patterns",
IEEE TPAMI 1991), then report the RMS of the remaining position error (ATE).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .transforms import Pose


def umeyama(src, dst, with_scale: bool = True) -> tuple[float, np.ndarray, np.ndarray]:
    """s, R, t with dst ~ s R src + t. src, dst: (N, 3), N >= 3, not all collinear."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 3 or len(src) < 3:
        raise ValueError(f"need two (N>=3, 3) arrays, got {src.shape} and {dst.shape}")
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    U, S, Vt = np.linalg.svd(cov)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1.0
    R = U @ D @ Vt
    var_s = float((xs ** 2).sum() / len(src))
    if var_s <= 0:
        raise ValueError("source points are all identical")
    s = float((S * np.diag(D)).sum() / var_s) if with_scale else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


@dataclass
class AlignedError:
    scale: float
    R: np.ndarray
    t: np.ndarray
    aligned: np.ndarray       # src mapped into the dst frame, (N, 3)
    errors: np.ndarray        # per-sample position error after alignment, (N,)

    @property
    def rmse(self) -> float:
        return float(np.sqrt(np.mean(self.errors ** 2)))


def ate(est, ref, with_scale: bool = True) -> AlignedError:
    """Absolute trajectory error of ``est`` positions against ``ref`` positions (same times, (N, 3) each)."""
    s, R, t = umeyama(est, ref, with_scale)
    aligned = s * np.asarray(est, float) @ R.T + t
    return AlignedError(s, R, t, aligned, np.linalg.norm(aligned - np.asarray(ref, float), axis=1))


@dataclass(frozen=True, eq=False)
class Sim3:
    """x -> s R x + t: a map frame (arbitrary scale) into the world."""
    s: float
    R: np.ndarray
    t: np.ndarray

    def pose(self, p: Pose) -> Pose:
        return Pose(self.R @ p.R, self.s * self.R @ p.t + self.t)

    def points(self, X: np.ndarray) -> np.ndarray:
        return self.s * np.asarray(X, float).reshape(-1, 3) @ self.R.T + self.t

    def inverse(self) -> Sim3:
        return Sim3(1.0 / self.s, self.R.T, -self.R.T @ self.t / self.s)

    def __matmul__(self, other: Sim3) -> Sim3:
        """x -> self(other(x))."""
        return Sim3(self.s * other.s, self.R @ other.R, self.s * self.R @ other.t + self.t)

    @staticmethod
    def identity() -> Sim3:
        return Sim3(1.0, np.eye(3), np.zeros(3))
