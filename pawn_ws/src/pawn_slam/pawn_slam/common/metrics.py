"""Trajectory error metrics beyond ATE (see align.ate), on time-matched positions (N, 3).

``est`` is already Sim(3)-aligned to ``ref`` (align.ate(...).aligned), so both are in metres in one frame.
- RPE (Sturm et al., IROS 2012, translation part): error of the motion over a fixed time ``delta``, which does not
  grow with the trajectory length the way ATE does: it shows local accuracy and drift rate.
- Local scale: the tracker's metres per reference metre over successive stretches of the path. A monocular
  tracker's scale drifts; one global Sim(3) hides that, a ratio far from 1 on a stretch shows it.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def path_length(p: np.ndarray) -> float:
    p = np.asarray(p, float)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


@dataclass(frozen=True)
class RPE:
    delta: float
    rmse: float          # m: RMS of |motion error| over all pairs (t, t + delta)
    relative: float      # sum |motion error| / sum |reference motion| (0.05 = 5 %)
    n: int


def rpe(t: np.ndarray, est: np.ndarray, ref: np.ndarray, delta: float = 1.0) -> RPE:
    """Relative translation error over pairs (t_i, first t_j >= t_i + delta); pairs more than 1.5 delta apart
    (a gap in the trajectory) are skipped."""
    t, est, ref = np.asarray(t, float), np.asarray(est, float), np.asarray(ref, float)
    j = np.searchsorted(t, t + delta - 1e-6)      # times carry float rounding
    ok = j < len(t)
    i, j = np.nonzero(ok)[0], j[ok]
    keep = t[j] - t[i] <= 1.5 * delta
    i, j = i[keep], j[keep]
    if not len(i):
        return RPE(delta, float("nan"), float("nan"), 0)
    d_ref = ref[j] - ref[i]
    err = np.linalg.norm((est[j] - est[i]) - d_ref, axis=1)
    moved = np.linalg.norm(d_ref, axis=1).sum()
    return RPE(delta, float(np.sqrt(np.mean(err ** 2))), float(err.sum() / moved) if moved > 0 else float("nan"),
               len(i))


def local_scale(est: np.ndarray, ref: np.ndarray, stretch: float = 1.0) -> np.ndarray:
    """|est displacement| / |ref displacement| over successive stretches whose reference displacement first
    reaches ``stretch`` metres (displacement, not path length, so jitter does not count as motion)."""
    est, ref = np.asarray(est, float), np.asarray(ref, float)
    out, a = [], 0
    for b in range(1, len(ref)):
        d = np.linalg.norm(ref[b] - ref[a])
        if d >= stretch:
            out.append(np.linalg.norm(est[b] - est[a]) / d)
            a = b
    return np.array(out)
