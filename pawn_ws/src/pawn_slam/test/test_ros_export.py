"""ROS 2 message builders, MCAP bags and the tracking-run export (skipped without a sourced ROS 2)."""
import numpy as np
import pytest

pytest.importorskip("rosbag2_py")

import cv2  # noqa: E402

from pawn_slam.common.camera_model import PinholeCamera  # noqa: E402
from pawn_slam.common.transforms import Pose, base_to_optical, rot_from_rpy  # noqa: E402
from pawn_slam.offline.export_bag import Sim3, write_track_bag  # noqa: E402
from pawn_slam.ros import msgs  # noqa: E402
from pawn_slam.ros.bag import BagWriter, read_bag  # noqa: E402
from pawn_slam.synthetic.scene import forward_back  # noqa: E402
from pawn_slam.tracking.base import TrackResult, TrackState  # noqa: E402

CAM = PinholeCamera(960, 720, [[920.8, 0, 484.8], [0, 916.0, 348.2], [0, 0, 1]], [0.0043, -0.0183, 0.0003, -0.0031, 0])


def test_messages_round_trip():
    p = Pose(rot_from_rpy(0.3, -0.2, 2.5), [1.0, -2.0, 0.5])
    q = msgs.from_pose_msg(msgs.pose_msg(p))
    assert np.allclose(q.R, p.R) and np.allclose(q.t, p.t)

    st = msgs.stamp(12.9999999999)
    assert (st.sec, st.nanosec) == (13, 0)
    assert msgs.to_sec(msgs.stamp(1797670836.25)) == pytest.approx(1797670836.25, abs=1e-6)

    X = np.random.default_rng(0).normal(size=(100, 3))
    assert np.allclose(msgs.pointcloud_to_xyz(msgs.pointcloud_xyz(0.0, "world", X)), X, atol=1e-6)

    assert msgs.image(0.0, "c", np.zeros((4, 5), np.uint8)).encoding == "mono8"
    m = msgs.image(0.0, "c", np.zeros((4, 5, 3), np.uint8))
    assert (m.encoding, m.width, m.height, m.step, len(m.data)) == ("bgr8", 5, 4, 15, 60)
    with pytest.raises(ValueError):
        msgs.image(0.0, "c", np.zeros((4, 5, 4), np.uint8))

    half = msgs.scaled_camera(CAM, 0.5)
    ci = msgs.camera_info(0.0, "c", half)
    assert (ci.width, ci.height) == (480, 360)
    assert np.allclose(np.reshape(ci.k, (3, 3)), [[460.4, 0, 242.4], [0, 458.0, 174.1], [0, 0, 1]])
    assert np.allclose(ci.d, CAM.D)


def test_bag_round_trip(tmp_path):
    with BagWriter(tmp_path / "b") as w:
        for k in range(5):
            w.write("/a", msgs.pose_stamped(10.0 + k, "world", Pose(t=[k, 0, 0])), 10.0 + k)
            w.write("/b", msgs.pointcloud_xyz(10.5 + k, "world", np.ones((3, 3)) * k), 10.5 + k)
        with pytest.raises(TypeError):
            w.write("/a", msgs.pointcloud_xyz(20.0, "world", np.ones((1, 3))), 20.0)
        assert w.count == 10
    got = list(read_bag(tmp_path / "b"))
    assert [g[0] for g in got] == ["/a", "/b"] * 5
    assert [g[2] for g in got] == pytest.approx([10, 10.5, 11, 11.5, 12, 12.5, 13, 13.5, 14, 14.5])
    assert [g[1].pose.position.x for g in got if g[0] == "/a"] == [0, 1, 2, 3, 4]
    assert [len(g) for g in (list(read_bag(tmp_path / "b", topics=["/b"])),)] == [5]


def _fake_run():
    """A tracker that is exactly a Sim(3) of the truth: map 0 for 30 frames, lost, map 1 (not aligned)."""
    mount = base_to_optical(11.6, (0.037, 0.0, 0.0))
    traj = forward_back(fps=5.0)[:40]
    gt = {t: T for t, T in traj}
    S = Sim3(0.4, rot_from_rpy(0.1, -0.2, 1.0), np.array([0.5, -1.0, 2.0]))   # map 0 -> world
    results = []
    for k, (t, T_wb) in enumerate(traj):
        T_wc = T_wb @ mount
        T_mc = Pose(S.R.T @ T_wc.R, S.R.T @ (T_wc.t - S.t) / S.s)            # S^-1 applied to the camera pose
        if k < 30:
            results.append(TrackResult(t, TrackState.OK, T_mc, 0, k % 10 == 0, 50, np.array([[100.0, 200.0]])))
        elif k == 30:
            results.append(TrackResult(t, TrackState.LOST, None, 0))
        else:
            results.append(TrackResult(t, TrackState.OK, T_mc, 1, False, 40))
    X_world = np.random.default_rng(1).uniform(-2, 5, size=(50, 3))
    X_map = (X_world - S.t) @ S.R / S.s
    clouds = {0: X_map, 10: X_map, 35: X_map}
    jpg = cv2.imencode(".jpg", np.full((360, 480, 3), 128, np.uint8))[1].tobytes()
    return results, [jpg] * len(results), {0: S}, gt, mount, clouds, X_world


@pytest.mark.parametrize("jpeg", [False, True])
def test_track_bag_is_aligned(tmp_path, jpeg):
    results, images, sims, gt, mount, clouds, X_world = _fake_run()
    n = write_track_bag(tmp_path / "bag", results, images, sims, gt.get, mount, msgs.scaled_camera(CAM, 0.5),
                        clouds, "tello1", jpeg=jpeg)
    by_topic: dict[str, list] = {}
    for topic, m, t in read_bag(tmp_path / "bag"):
        by_topic.setdefault(topic, []).append((t, m))
    assert sum(len(v) for v in by_topic.values()) == n

    poses = by_topic["/tello1/slam/pose"]
    assert len(poses) == 30                                    # map 0 only: map 1 has no alignment
    for (t, m), t_gt in zip(poses, sorted(gt)[:30]):       # bag times are integer ns: compare by order
        assert t == pytest.approx(t_gt, abs=1e-9)
        p = msgs.from_pose_msg(m.pose)
        assert np.allclose(p.t, gt[t_gt].t, atol=1e-9) and np.allclose(p.R, gt[t_gt].R, atol=1e-9)
    assert len(by_topic["/tello1/slam/path"][-1][1].poses) == 30
    assert len(by_topic["/tello1/reference/path"][-1][1].poses) == 40

    tf = by_topic["/tf"][0][1].transforms
    assert [(x.header.frame_id, x.child_frame_id) for x in tf] == \
        [("world", "tello1/base_link"), ("tello1/base_link", "tello1/camera_optical_frame")]
    assert tf[1].transform.translation.x == pytest.approx(0.037)

    clouds = by_topic["/tello1/slam/map_points"]
    assert len(clouds) == 2                                    # frame 35 is in the unaligned map 1
    assert np.allclose(msgs.pointcloud_to_xyz(clouds[0][1]), X_world, atol=1e-4)

    img_topic = "/tello1/slam/debug_image/compressed" if jpeg else "/tello1/slam/debug_image"
    assert len(by_topic[img_topic]) == 40 and len(by_topic["/tello1/slam/camera_info"]) == 40
    assert by_topic["/tello1/slam/camera_info"][0][1].header.frame_id == "tello1/camera_optical_frame"

    # an earlier bag in the same place is replaced, anything else is not touched
    write_track_bag(tmp_path / "bag", results[:5], images, sims, gt.get, mount, CAM, {}, "tello1")
    assert len(list(read_bag(tmp_path / "bag", topics=["/tello1/slam/pose"]))) == 5
    (tmp_path / "other").mkdir()
    with pytest.raises(FileExistsError):
        write_track_bag(tmp_path / "other", results, images, sims, gt.get, mount, CAM, {}, "tello1")


def test_track_cli_writes_bag(tmp_path):
    from pawn_slam.offline.track import main
    cam_yaml = tmp_path / "half.yaml"
    cam_yaml.write_text(
        "image_width: 480\nimage_height: 360\ncamera_name: half\n"
        "camera_matrix: {rows: 3, cols: 3, data: [460.4, 0, 242.4, 0, 458.0, 174.1, 0, 0, 1]}\n"
        "distortion_model: plumb_bob\n"
        "distortion_coefficients: {rows: 1, cols: 5, data: [0.0043, -0.0183, 0.0003, -0.0031, 0]}\n")
    out = tmp_path / "out"
    assert main(["synthetic:forward_back", "-o", str(out), "--step", "6", "--camera", str(cam_yaml),
                 "--bag", "--bag-scale", "1.0"]) == 0
    topics = {topic for topic, _, _ in read_bag(out / "bag")}
    assert topics == {"/tf", "/drone_1/slam/pose", "/drone_1/slam/path", "/drone_1/slam/map_points",
                      "/drone_1/slam/debug_image", "/drone_1/slam/camera_info",
                      "/drone_1/reference/pose", "/drone_1/reference/path"}
    img = next(m for topic, m, _ in read_bag(out / "bag", topics=["/drone_1/slam/debug_image"]))
    assert (img.width, img.height, img.encoding) == (480, 360, "bgr8")
    assert (out / "track.png").exists() and (out / "map0.tum").exists()


def test_descriptor_cloud_round_trip():
    rng = np.random.default_rng(0)
    xyz, des = rng.normal(size=(40, 3)), rng.integers(0, 256, (40, 32), np.uint8)
    for a in (xyz, np.asfortranarray(xyz), xyz[:0]):            # rotated points come in Fortran order
        m = msgs.descriptor_cloud(1.5, "world", a, des[:len(a)])
        p, d = msgs.from_descriptor_cloud(m)
        assert np.allclose(p, a, atol=1e-6) and np.array_equal(d, des[:len(a)])
        assert m.width == len(a) and len(m.data) == 44 * len(a)
    v = msgs.pointcloud_xyzv(1.5, "world", np.asfortranarray(xyz), np.arange(40), "drone")
    assert np.allclose(msgs.pointcloud_to_xyz(v), xyz, atol=1e-6) and v.fields[3].name == "drone"
