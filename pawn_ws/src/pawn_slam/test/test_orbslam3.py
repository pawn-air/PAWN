"""ORB-SLAM3 backend: settings always; the real driver only where scripts/build_orbslam3.sh was run."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from pawn_slam.common.align import ate  # noqa: E402
from pawn_slam.common.camera_model import PinholeCamera  # noqa: E402
from pawn_slam.synthetic.scene import Room, SyntheticSequence  # noqa: E402
from pawn_slam.tracking.base import TrackState, segments  # noqa: E402
from pawn_slam.tracking.orbslam3 import DEFAULT_EXECUTABLE, DEFAULT_VOCABULARY, ORBSLAM3Tracker, settings_yaml  # noqa: E402,E501

CAM = PinholeCamera(480, 360, [[460.4, 0, 242.4], [0, 458.0, 174.1], [0, 0, 1]], [0.0043, -0.0183, 0.0003, -0.0031, 0],
                    "half")
built = DEFAULT_EXECUTABLE.exists() and DEFAULT_VOCABULARY.exists()


def test_settings_read_by_opencv(tmp_path):
    """ORB-SLAM3 reads its settings with cv::FileStorage: the same reader must accept ours."""
    p = tmp_path / "s.yaml"
    p.write_text(settings_yaml(CAM, 14.6, n_features=1200))
    fs = cv2.FileStorage(str(p), cv2.FILE_STORAGE_READ)
    assert fs.getNode("File.version").string() == "1.0"
    assert fs.getNode("Camera.type").string() == "PinHole"
    assert fs.getNode("Camera1.fx").real() == pytest.approx(460.4)
    assert fs.getNode("Camera1.k2").real() == pytest.approx(-0.0183)
    assert fs.getNode("Camera1.p2").real() == pytest.approx(-0.0031)
    assert (fs.getNode("Camera.width").real(), fs.getNode("Camera.height").real()) == (480, 360)
    assert fs.getNode("Camera.fps").real() == 15
    assert fs.getNode("ORBextractor.nFeatures").real() == 1200
    assert fs.getNode("Viewer.ViewpointF").real() == 500
    fs.release()


def test_missing_driver_says_how_to_build(tmp_path):
    with pytest.raises(FileNotFoundError, match="build_orbslam3.sh"):
        ORBSLAM3Tracker(CAM, 10.0, executable=tmp_path / "nope", workdir=tmp_path)


@pytest.mark.skipif(not built, reason="ORB-SLAM3 not built (scripts/build_orbslam3.sh)")
def test_orbslam3_tracks_synthetic_room(tmp_path):
    seq = SyntheticSequence.make(CAM, "forward_back", fps=10.0, room=Room(px_per_m=80))
    with ORBSLAM3Tracker(CAM, 10.0, n_features=1000, realtime=False, workdir=tmp_path) as tr:
        online = [tr.track(t, img) for t, img in seq.frames()]
        lm, alive = tr.landmarks()
        assert len(lm) > 100 and lm.des.shape == (len(lm), 32) and lm.n_obs.min() >= 1
        assert alive == [online[-1].map_id] and len(tr.map_points()) > 100
        f = tr.features()
        assert len(f) > 300 and f.des.shape == (len(f), 32) and np.abs(f.xn).max() < 0.6
        results, points = tr.finish(online)

    states = [r.state for r in results]
    first_ok = states.index(TrackState.OK)
    assert first_ok < 15
    assert states[first_ok:].count(TrackState.OK) >= 0.9 * (len(states) - first_ok)
    assert any(r.keyframe for r in online) and all(r.keypoints is not None for r in online)
    segs = segments(results)
    assert len(segs) == 1 and set(points) == set(segs)

    gt = {round(t, 6): seq.T_world_cam(i).t for i, (t, _) in enumerate(seq.trajectory)}
    ts, ps = next(iter(segs.values()))
    e = ate(np.array([p.t for p in ps]), np.array([gt[round(t, 6)] for t in ts]))
    assert e.rmse < 0.03                       # metres, on a ~5.8 m path
    assert len(points[next(iter(segs))]) > 100
