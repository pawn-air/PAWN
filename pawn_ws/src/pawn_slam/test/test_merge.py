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
    from pawn_slam.offline.view_cloud import load
    _, _, path = load(tmp_path / "dense")                                    # the camera path for Rerun
    assert len(path) > 20 and np.ptp(path[:, 0]) > 2.0                       # forward and back over ~3 m
    lo, hi = np.array([-1.5, -3.0, 0.0]), np.array([6.0, 3.0, 3.0])         # the room
    assert len(xyz) > 500 and rgb is not None
    assert np.median(np.abs(xyz[:, None, :] - [lo, hi]).min(axis=(1, 2))) < 0.15


def test_fixed_scale_takes_the_biggest_map_in_metres():
    from pawn_slam.common.transforms import Pose
    from pawn_slam.tracking.base import TrackResult, TrackState
    ahead = Pose(np.eye(3), np.array([0.1, -0.2, 0.5]))            # optical frame: right, down, ahead
    res = [TrackResult(0.0, TrackState.OK, Pose(np.eye(3), np.zeros(3)), map_id=0),
           TrackResult(0.1, TrackState.OK, ahead, map_id=1),
           TrackResult(0.2, TrackState.OK, ahead, map_id=1),
           TrackResult(0.3, TrackState.LOST, None, map_id=1)]
    mid, poses = densify.fixed_scale_poses(res, 2.0)
    assert mid == 1 and sorted(poses) == [0.1, 0.2]
    assert np.allclose(poses[0.1].t, [1.0, -0.2, 0.4])            # 2 x (ahead 0.5, left -0.1, up 0.2)
    assert np.allclose(poses[0.1].R @ [0, 0, 1], [1, 0, 0])        # the camera looks along world x
    assert densify.fixed_scale_poses([], 2.0) == (-1, {})


def test_densify_with_fixed_scale(tmp_path):
    """No telemetry used: with M right (the reference tracker's unit is 0.24 m here) the synthetic room comes out where
    it is. M far off puts the scene outside plane_sweep's 0.7-12 m and gives no points."""
    src = "synthetic:forward_back"
    merge.run([src], tmp_path, tracker="reference", step=4)
    assert densify.main([src, "-o", str(tmp_path / "dense"), "--track", str(tmp_path / "run1" / "track"),
                         "--fixed-scale", "0.24", "--spacing", "0.8", "--scale", "0.25", "--min-views", "1",
                         "--voxel", "0.05"]) == 0
    xyz, rgb = read_ply(tmp_path / "dense" / "dense.ply")
    assert len(xyz) > 200 and rgb is not None
    lo, hi = np.array([-1.5, -3.0, 0.0]), np.array([6.0, 3.0, 3.0])         # the room, less exact than fused
    assert np.median(np.abs(xyz[:, None, :] - [lo, hi]).min(axis=(1, 2))) < 0.4
