"""A densify output in Rerun: the coloured cloud and the camera's path (red, green dot = start).

    ~/.venvs/pawn-viz/bin/python -m pawn_slam.offline.view_cloud <densify output folder>        # writes cloud.rrd
    ~/.venvs/pawn-viz/bin/rerun <folder>/cloud.rrd

Runs with the Python that has the rerun-sdk (the pawn-viz venv); needs only numpy besides. ``./pawn.sh cloud`` does both.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

from ..mapping.cloud import read_ply


def load(folder: Path) -> tuple[np.ndarray, np.ndarray | None, np.ndarray]:
    """xyz, rgb (or None) of dense.ply and the camera positions of path.tum ((0, 3) without it)."""
    xyz, rgb = read_ply(folder / "dense.ply")
    path = np.zeros((0, 3))
    if (folder / "path.tum").exists():
        path = np.loadtxt(folder / "path.tum", comments="#", usecols=(1, 2, 3), ndmin=2)
    return xyz, rgb, path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="densify output -> Rerun recording (cloud + camera path)")
    ap.add_argument("folder", type=Path, help="output folder of pawn_slam.offline.densify")
    ap.add_argument("-o", "--output", type=Path, help="the .rrd to write (default: <folder>/cloud.rrd)")
    a = ap.parse_args(argv)
    import rerun as rr

    xyz, rgb, path = load(a.folder)
    rr.init("pawn_cloud")
    rr.save(str(a.output or a.folder / "cloud.rrd"))
    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)        # x ahead, y left, z up
    rr.log("world/cloud", rr.Points3D(xyz, colors=rgb, radii=0.01), static=True)
    if len(path):
        rr.log("world/path", rr.LineStrips3D([path], colors=[255, 40, 40], radii=0.02), static=True)
        rr.log("world/start", rr.Points3D(path[:1], colors=[40, 200, 40], radii=0.08), static=True)
    print(f"{len(xyz)} points, path of {len(path)} poses -> {a.output or a.folder / 'cloud.rrd'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
