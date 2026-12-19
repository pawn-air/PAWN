"""Small point cloud helpers (numpy only): voxel grid, isolated points, PLY files."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

_OFFSET, _SPAN = 1 << 20, 1 << 21          # voxel indices -2^20 .. 2^20: 50 km at 5 cm


def _keys(xyz: np.ndarray, size: float) -> np.ndarray:
    i = np.floor(np.asarray(xyz, float) / size).astype(np.int64) + _OFFSET
    if len(i) and (i.min() < 1 or i.max() >= _SPAN - 1):
        raise ValueError("points too far away for this voxel size")
    return (i[:, 0] * _SPAN + i[:, 1]) * _SPAN + i[:, 2]


def voxel_downsample(xyz: np.ndarray, size: float, *values: np.ndarray) -> tuple[np.ndarray, ...]:
    """One point (the centroid) per occupied voxel; ``values`` (N, ...) are averaged the same way."""
    xyz = np.asarray(xyz, float).reshape(-1, 3)
    _, inv, n = np.unique(_keys(xyz, size), return_inverse=True, return_counts=True)
    out = []
    for v in (xyz, *values):
        v = np.asarray(v, float)
        flat = v.reshape(len(v), math.prod(v.shape[1:]))
        s = np.stack([np.bincount(inv, flat[:, k], len(n)) for k in range(flat.shape[1])], axis=1) / n[:, None]
        out.append(s.reshape(len(n), *v.shape[1:]))
    return tuple(out)


def crowded(xyz: np.ndarray, size: float, min_points: int) -> np.ndarray:
    """Mask of points with at least ``min_points`` points (itself included) in the 3x3x3 block of ``size`` voxels
    around it. Badly triangulated points float alone; real surfaces do not."""
    xyz = np.asarray(xyz, float).reshape(-1, 3)
    if not len(xyz):
        return np.zeros(0, bool)
    cells, inv, n = np.unique(_keys(xyz, size), return_inverse=True, return_counts=True)
    total = np.zeros(len(cells), np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                q = cells + (dx * _SPAN + dy) * _SPAN + dz
                i = np.minimum(np.searchsorted(cells, q), len(cells) - 1)
                total += np.where(cells[i] == q, n[i], 0)
    return total[inv] >= min_points


def write_ply(path: str | Path, xyz: np.ndarray, rgb: np.ndarray | None = None) -> None:
    """Binary PLY (MeshLab, CloudCompare, Open3D, Blender). ``rgb``: (N, 3) 0..255."""
    xyz = np.asarray(xyz, np.float32).reshape(-1, 3)
    fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if rgb is not None:
        fields += [("red", "u1"), ("green", "u1"), ("blue", "u1")]
    a = np.zeros(len(xyz), fields)
    for k, name in enumerate("xyz"):
        a[name] = xyz[:, k]
    if rgb is not None:
        for k, name in enumerate(("red", "green", "blue")):
            a[name] = np.clip(np.asarray(rgb)[:, k], 0, 255)
    types = {"<f4": "float", "u1": "uchar", "|u1": "uchar"}
    head = ["ply", "format binary_little_endian 1.0", f"element vertex {len(a)}",
            *(f"property {types[t]} {n}" for n, t in fields), "end_header", ""]
    Path(path).write_bytes("\n".join(head).encode("ascii") + a.tobytes())


def read_ply(path: str | Path) -> tuple[np.ndarray, np.ndarray | None]:
    """A file of :func:`write_ply`: xyz and rgb (or None)."""
    data = Path(path).read_bytes()
    end = data.index(b"end_header\n") + len(b"end_header\n")
    head = data[:end].decode("ascii").splitlines()
    props = [line.split()[1:] for line in head if line.startswith("property")]
    a = np.frombuffer(data[end:], [(n, {"float": "<f4", "uchar": "u1"}[t]) for t, n in props])
    xyz = np.stack([a[k] for k in "xyz"], axis=1).astype(float)
    return xyz, np.stack([a[k] for k in ("red", "green", "blue")], 1) if "red" in a.dtype.names else None
