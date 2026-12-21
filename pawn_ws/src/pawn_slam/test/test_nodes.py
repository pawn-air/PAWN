"""The ROS nodes in one process: the bridge on a fake GCS, the SLAM node on a short synthetic flight."""
import json
import time

import cv2
import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import CompressedImage, PointCloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from pawn_slam.common.camera_model import PinholeCamera  # noqa: E402
from pawn_slam.live.pipeline import FIELDS  # noqa: E402
from pawn_slam.nodes.common import image_topic, telemetry_msg, telemetry_topic  # noqa: E402
from pawn_slam.nodes.gcs_bridge import GcsBridge  # noqa: E402
from pawn_slam.nodes.slam_node import SlamNode  # noqa: E402
from pawn_slam.ros import msgs  # noqa: E402
from pawn_slam.synthetic.scene import Room, SyntheticSequence  # noqa: E402
from pawn_slam.synthetic.telemetry import simulate_telemetry  # noqa: E402

from test_live import FakeGcs  # noqa: E402


@pytest.fixture
def ros(monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init(domain_id=83)
    ex = SingleThreadedExecutor()
    yield ex
    ex.shutdown()
    rclpy.try_shutdown()


def spin_until(ex, cond, timeout=15.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, "timed out"
        ex.spin_once(timeout_sec=0.05)


def test_bridge_republishes_and_cannot_send(ros):
    gcs = FakeGcs()
    # gcs_drone given: the fake GCS has no /api/status (pick_drone is tested in test_live)
    bridge = GcsBridge(parameter_overrides=[Parameter("url", value=f"http://127.0.0.1:{gcs.port}"),
                                            Parameter("drone_id", value=1), Parameter("gcs_drone", value="tello1")])
    probe = rclpy.create_node("probe")
    img, tel = [], []
    probe.create_subscription(CompressedImage, image_topic("drone_1"), img.append, 10)
    probe.create_subscription(String, telemetry_topic("drone_1"), tel.append, 10)
    ros.add_node(probe)
    ros.add_node(bridge)
    try:
        spin_until(ros, lambda: len(img) > 3 and len(tel) > 3)
        assert bytes(img[0].data) == b"JPEG" and img[0].header.frame_id == "drone_1/camera_optical_frame"
        assert msgs.to_sec(img[0].header.stamp) >= 200.0
        d = json.loads(tel[0].data)
        assert d["drone"] == "tello1" and d["t"] == 100.0 + d["state"]["h"]
        assert list(bridge.subscriptions) == [] and gcs.received == []
    finally:
        bridge.destroy_node()
        probe.destroy_node()


def test_slam_node_publishes_metric_poses(ros, tmp_path):
    cam = PinholeCamera(480, 360, [[460.4, 0, 242.4], [0, 458.0, 174.1], [0, 0, 1]], [0, 0, 0, 0, 0])
    (tmp_path / "cam.yaml").write_text(
        "image_width: 480\nimage_height: 360\ncamera_name: half\ndistortion_model: plumb_bob\n"
        "camera_matrix: {rows: 3, cols: 3, data: [460.4, 0, 242.4, 0, 458.0, 174.1, 0, 0, 1]}\n"
        "distortion_coefficients: {rows: 1, cols: 5, data: [0, 0, 0, 0, 0]}\n")
    seq = SyntheticSequence.make(cam, "forward_back", fps=10.0, room=Room(px_per_m=80))
    tel = simulate_telemetry(seq.trajectory, delay=0.0)
    node = SlamNode(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
        tracker="reference", camera=str(tmp_path / "cam.yaml"), workdir=str(tmp_path), time_offset=0.0).items()])
    probe = rclpy.create_node("probe")
    poses, status, landmarks, keyframes = [], [], [], []
    probe.create_subscription(PoseStamped, "/drone_1/slam/pose", poses.append, 200)
    probe.create_subscription(String, "/drone_1/slam/status", lambda m: status.append(json.loads(m.data)), 200)
    probe.create_subscription(PointCloud2, "/drone_1/slam/landmarks", landmarks.append, 200)
    probe.create_subscription(PointCloud2, "/drone_1/slam/keyframe", keyframes.append, 200)
    pub_i = probe.create_publisher(CompressedImage, image_topic("drone_1"), 5)
    pub_t = probe.create_publisher(String, telemetry_topic("drone_1"), 50)
    ros.add_node(probe)
    ros.add_node(node)
    try:
        spin_until(ros, lambda: pub_i.get_subscription_count() and pub_t.get_subscription_count())
        k, sent = 0, 0
        for t, gray in seq.frames():
            if t > 6.0:
                break
            while k < len(tel) and tel.t[k] <= t + 0.2:         # ahead, so that no pose waits for telemetry
                pub_t.publish(telemetry_msg({"drone": "tello1", "t": tel.t[k], "state": {f: tel[f][k] for f in FIELDS}}))
                k += 1
            pub_i.publish(msgs.compressed_image(t, "c", cv2.imencode(".jpg", gray)[1].tobytes()))
            sent += 1
            spin_until(ros, lambda: len(status) >= sent)        # one at a time: nothing may be skipped
    finally:
        node.destroy_node()
        probe.destroy_node()
    assert status[-1]["state"] == "ok" and status[-1]["source"] == "slam" and status[-1]["scale"] > 0
    # the floor and the walls of the room are where they are: the landmarks are metric and level
    xyz, des = msgs.from_descriptor_cloud(landmarks[-1])
    assert len(xyz) > 100 and des.shape == (len(xyz), 32) and landmarks[-1].header.frame_id == "world"
    r = seq.room
    gap = abs(xyz[:, :, None] - [[r.lo[i], r.hi[i]] for i in range(3)]).min(axis=(1, 2))
    assert np.median(gap) < 0.15 and len(msgs.from_descriptor_cloud(keyframes[-1])[0]) > 300
    last, truth = poses[-1], dict(seq.trajectory)
    t = msgs.to_sec(last.header.stamp)
    gt = truth[min(truth, key=lambda x: abs(x - t))].t
    assert gt[0] > 2.9 and abs(last.pose.position.x - gt[0]) < 0.3 and abs(last.pose.position.z - gt[2]) < 0.15


def test_global_map_node_connects_two_drones(ros, tmp_path):
    from sensor_msgs.msg import PointCloud2
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from pawn_slam.common.transforms import Pose
    from pawn_slam.mapping.cloud import read_ply
    from pawn_slam.nodes.global_map_node import GlobalMapNode
    from test_mapping import World, start

    w, S = World(), {"drone_1": start(0, 0, 0), "drone_2": start(0.5, -1.0, 40)}
    node = GlobalMapNode(parameter_overrides=[Parameter("drones", value=list(S)), Parameter("output", value=str(tmp_path))])
    probe = rclpy.create_node("probe")
    latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clouds, tf, status = [], [], []
    probe.create_subscription(PointCloud2, "/global_map/pointcloud", clouds.append, latched)
    probe.create_subscription(TFMessage, "/tf_static", tf.append, latched)
    probe.create_subscription(String, "/global_map/status", lambda m: status.append(json.loads(m.data)), latched)
    pubs = {(d, k): probe.create_publisher(t, f"/{d}/slam/{k}", 10) for d in S for k, t in (
        ("landmarks", PointCloud2), ("keyframe", PointCloud2), ("keyframe_pose", PoseStamped))}
    save = probe.create_client(Trigger, "/global_map/save")
    ros.add_node(probe)
    ros.add_node(node)
    try:
        spin_until(ros, lambda: all(p.get_subscription_count() for p in pubs.values()) and save.service_is_ready())
        for d, st in S.items():
            lm = w.landmarks(st)
            pubs[d, "landmarks"].publish(msgs.descriptor_cloud(1.0, f"{d}/world", lm.xyz, lm.des))
        spin_until(ros, lambda: status and status[-1]["points"] > 0)
        assert status[-1]["drones"]["drone_1"]["placed"] and not status[-1]["drones"]["drone_2"]["placed"]
        for k in range(4):
            f, T = w.keyframe(S["drone_2"], Pose(np.eye(3), [0.3 * k, 0, 1.0]))
            a = msgs.descriptor_cloud(2.0 + k, "c", np.column_stack([f.xn, np.ones(len(f))]), f.des)
            b = msgs.pose_stamped(2.0 + k, "drone_2/world", T)
            for name, m in ((("keyframe", a), ("keyframe_pose", b)) if k % 2 else (("keyframe_pose", b), ("keyframe", a))):
                pubs["drone_2", name].publish(m)
        spin_until(ros, lambda: status[-1]["drones"]["drone_2"]["placed"])
        spin_until(ros, lambda: tf and any(x.child_frame_id == "drone_2/world" for x in tf[-1].transforms))
        t = next(x for x in tf[-1].transforms if x.child_frame_id == "drone_2/world")
        assert t.header.frame_id == "world"
        got = msgs.from_pose_msg(msgs.pose_msg(Pose.from_quat(
            [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z],
            [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w])))
        assert np.linalg.norm(got.t - S["drone_2"].t) < 0.06 and np.allclose(got.R, S["drone_2"].R, atol=0.02)
        answer = save.call_async(Trigger.Request())
        spin_until(ros, answer.done)
        assert answer.result().success, answer.result().message
        n = len(read_ply(next(tmp_path.glob("*.ply")))[0])
        assert n == status[-1]["points"] > 500 and clouds[-1].width == n
    finally:
        node.destroy_node()
        probe.destroy_node()
