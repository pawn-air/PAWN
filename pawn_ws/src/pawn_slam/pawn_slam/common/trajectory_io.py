"""Trajectories as TUM text files: one pose per line, ``t tx ty tz qx qy qz qw`` (s, m, quaternion x y z w).

The format ORB-SLAM3 writes and evaluation tools (evo, TUM scripts) read. Lines starting with ``#`` are comments.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .transforms import Pose


def write_tum(path: str | Path, times, poses, comment: str | None = None) -> None:
    lines = []
    if comment:
        lines += [f"# {c}" for c in comment.splitlines()]
    lines.append("# t tx ty tz qx qy qz qw")
    for t, p in zip(times, poses):
        q = p.quat
        lines.append(f"{t:.6f} {p.t[0]:.6f} {p.t[1]:.6f} {p.t[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}")
    Path(path).write_text("\n".join(lines) + "\n", "utf-8")


def read_tum(path: str | Path) -> tuple[np.ndarray, list[Pose]]:
    times, poses = [], []
    for n, line in enumerate(Path(path).read_text("utf-8").splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        v = line.split()
        if len(v) != 8:
            raise ValueError(f"{path}:{n}: expected 8 values, got {len(v)}")
        v = [float(x) for x in v]
        times.append(v[0])
        poses.append(Pose.from_quat(v[1:4], v[4:8]))
    return np.array(times), poses
