"""The ROS nodes in one process: the bridge on a fake GCS, the SLAM node on a short synthetic flight."""
import json
import time

import cv2
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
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
    bridge = GcsBridge(parameter_overrides=[Parameter("url", value=f"http://127.0.0.1:{gcs.port}")])
    probe = rclpy.create_node("probe")
    img, tel = [], []
    probe.create_subscription(CompressedImage, image_topic("tello1"), img.append, 10)
    probe.create_subscription(String, telemetry_topic("tello1"), tel.append, 10)
    ros.add_node(probe)
    ros.add_node(bridge)
    try:
        spin_until(ros, lambda: len(img) > 3 and len(tel) > 3)
        assert bytes(img[0].data) == b"JPEG" and img[0].header.frame_id == "tello1/camera_optical_frame"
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
    poses, status = [], []
    probe.create_subscription(PoseStamped, "/tello1/slam/pose", poses.append, 200)
    probe.create_subscription(String, "/tello1/slam/status", lambda m: status.append(json.loads(m.data)), 200)
    pub_i = probe.create_publisher(CompressedImage, image_topic("tello1"), 5)
    pub_t = probe.create_publisher(String, telemetry_topic("tello1"), 50)
    ros.add_node(probe)
    ros.add_node(node)
    try:
        spin_until(ros, lambda: pub_i.get_subscription_count() and pub_t.get_subscription_count())
        k, sent = 0, 0
        for t, gray in seq.frames():
            if t > 6.0:
                break
            while k < len(tel) and tel.t[k] <= t + 0.2:         # ahead, so that no pose waits for telemetry
                pub_t.publish(telemetry_msg({"t": tel.t[k], "state": {f: tel[f][k] for f in FIELDS}}))
                k += 1
            pub_i.publish(msgs.compressed_image(t, "c", cv2.imencode(".jpg", gray)[1].tobytes()))
            sent += 1
            spin_until(ros, lambda: len(status) >= sent)        # one at a time: nothing may be skipped
    finally:
        node.destroy_node()
        probe.destroy_node()
    assert status[-1]["state"] == "ok" and status[-1]["source"] == "slam" and status[-1]["scale"] > 0
    last, truth = poses[-1], dict(seq.trajectory)
    t = msgs.to_sec(last.header.stamp)
    gt = truth[min(truth, key=lambda x: abs(x - t))].t
    assert gt[0] > 2.9 and abs(last.pose.position.x - gt[0]) < 0.3 and abs(last.pose.position.z - gt[2]) < 0.15
