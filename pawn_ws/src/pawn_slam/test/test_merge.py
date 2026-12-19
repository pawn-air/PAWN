"""The merge and densify commands on synthetic flights, with the reference tracker (no ORB-SLAM3 needed)."""
import numpy as np
import pytest

pytest.importorskip("cv2")
pytest.importorskip("matplotlib")

from pawn_slam.mapping.cloud import read_ply  # noqa: E402
from pawn_slam.offline import densify, merge  # noqa: E402


def test_merge_then_densify(tmp_path):
    sources = ["synthetic:forward_back", "synthetic:forward_back@0.4,0.6,-10"]
    m = merge.run(sources, tmp_path, tracker="reference", step=4)
    error, yaw = m.errors["run2"]
    assert error < 0.15 and yaw < 1.5 and len(m.xyz) > 500
    assert len(read_ply(tmp_path / "merged.ply")[0]) == len(m.xyz)
    for f in ("merged.png", "run1.tum", "run2.tum"):
        assert (tmp_path / f).stat().st_size > 1000

    assert densify.main([sources[0], "-o", str(tmp_path / "dense"), "--track", str(tmp_path / "run1" / "track"),
                         "--spacing", "0.8", "--scale", "0.25", "--min-views", "1", "--voxel", "0.05"]) == 0
    xyz, rgb = read_ply(tmp_path / "dense" / "dense.ply")
    lo, hi = np.array([-1.5, -3.0, 0.0]), np.array([6.0, 3.0, 3.0])         # the room
    assert len(xyz) > 500 and rgb is not None
    assert np.median(np.abs(xyz[:, None, :] - [lo, hi]).min(axis=(1, 2))) < 0.15
