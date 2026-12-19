"""numpy / pawn_slam types <-> ROS 2 messages. Needs a sourced ROS 2 environment (only this package does).

Used by the offline bag writer now and by the live nodes in phase 4, so both publish identical messages.
"""
from __future__ import annotations

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose as PoseMsg
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose


def stamp(t: float) -> Time:
    sec = int(np.floor(t))
    nanosec = int(round((t - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)


def to_sec(st: Time) -> float:
    return st.sec + st.nanosec * 1e-9


def header(t: float, frame: str) -> Header:
    return Header(stamp=stamp(t), frame_id=frame)


def pose_msg(p: Pose) -> PoseMsg:
    m = PoseMsg()
    m.position.x, m.position.y, m.position.z = (float(v) for v in p.t)
    q = p.quat
    m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = (float(v) for v in q)
    return m


def from_pose_msg(m: PoseMsg) -> Pose:
    return Pose.from_quat([m.position.x, m.position.y, m.position.z],
                          [m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w])


def pose_stamped(t: float, frame: str, p: Pose) -> PoseStamped:
    return PoseStamped(header=header(t, frame), pose=pose_msg(p))


def transform(t: float, parent: str, child: str, p: Pose) -> TransformStamped:
    """TF parent -> child where ``p`` is T_parent_child."""
    m = TransformStamped(header=header(t, parent), child_frame_id=child)
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in p.t)
    q = p.quat
    r = m.transform.rotation
    r.x, r.y, r.z, r.w = (float(v) for v in q)
    return m


def tf_message(transforms: list[TransformStamped]) -> TFMessage:
    return TFMessage(transforms=transforms)


def path(t: float, frame: str, times, poses) -> Path:
    return Path(header=header(t, frame), poses=[pose_stamped(ti, frame, p) for ti, p in zip(times, poses)])


def image(t: float, frame: str, img: np.ndarray) -> Image:
    """uint8 image: (H, W) -> mono8, (H, W, 3) BGR -> bgr8."""
    img = np.ascontiguousarray(img, np.uint8)
    if img.ndim == 2:
        enc, step = "mono8", img.shape[1]
    elif img.ndim == 3 and img.shape[2] == 3:
        enc, step = "bgr8", img.shape[1] * 3
    else:
        raise ValueError(f"unsupported image shape {img.shape}")
    return Image(header=header(t, frame), height=img.shape[0], width=img.shape[1], encoding=enc,
                 is_bigendian=0, step=step, data=img.tobytes())


def compressed_image(t: float, frame: str, data: bytes, fmt: str = "jpeg") -> CompressedImage:
    """Already-encoded image bytes (``fmt`` jpeg or png); image_transport's topic name is <base>/compressed."""
    return CompressedImage(header=header(t, frame), format=fmt, data=bytes(data))


def camera_info(t: float, frame: str, cam: PinholeCamera) -> CameraInfo:
    K = cam.K
    return CameraInfo(header=header(t, frame), height=cam.height, width=cam.width, distortion_model="plumb_bob",
                      d=[float(v) for v in cam.D], k=[float(v) for v in K.ravel()],
                      r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                      p=[float(v) for v in np.hstack([K, np.zeros((3, 1))]).ravel()])


def scaled_camera(cam: PinholeCamera, s: float) -> PinholeCamera:
    """The same lens for an image resized by ``s`` (distortion is in normalised coordinates: unchanged)."""
    K = cam.K.copy()
    K[0, :] *= s
    K[1, :] *= s
    return PinholeCamera(int(round(cam.width * s)), int(round(cam.height * s)), K, cam.D, cam.name)


_XYZ_FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]


def pointcloud_xyz(t: float, frame: str, pts: np.ndarray) -> PointCloud2:
    pts = np.ascontiguousarray(np.asarray(pts, np.float32).reshape(-1, 3))
    return PointCloud2(header=header(t, frame), height=1, width=len(pts), fields=_XYZ_FIELDS, is_bigendian=False,
                       point_step=12, row_step=12 * len(pts), data=pts.tobytes(), is_dense=True)


_DES_FIELDS = [PointField(name=f"d{k}", offset=12 + 4 * k, datatype=PointField.UINT32, count=1) for k in range(8)]


def descriptor_cloud(t: float, frame: str, xyz: np.ndarray, des: np.ndarray) -> PointCloud2:
    """Points with their ORB descriptors (32 bytes, as the uint32 fields d0..d7)."""
    data = np.empty(len(xyz), [("xyz", "<f4", 3), ("des", "u1", 32)])
    data["xyz"], data["des"] = xyz, des
    return PointCloud2(header=header(t, frame), height=1, width=len(xyz), fields=_XYZ_FIELDS + _DES_FIELDS,
                       is_bigendian=False, point_step=44, row_step=44 * len(xyz), data=data.tobytes(), is_dense=True)


def from_descriptor_cloud(m: PointCloud2) -> tuple[np.ndarray, np.ndarray]:
    """(N, 3) points and (N, 32) descriptors of a :func:`descriptor_cloud`."""
    if m.point_step != 44 or [f.name for f in m.fields] != ["x", "y", "z", *(f"d{k}" for k in range(8))]:
        raise ValueError("not a cloud with ORB descriptors")
    raw = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, 44)
    return pointcloud_to_xyz(m).astype(float), raw[:, 12:].copy()


def pointcloud_xyzv(t: float, frame: str, pts: np.ndarray, value: np.ndarray, name: str) -> PointCloud2:
    """x, y, z and one more float32 field."""
    a = np.column_stack([np.asarray(pts, np.float32).reshape(-1, 3), np.asarray(value, np.float32)])
    a = np.ascontiguousarray(a, np.float32)
    fields = _XYZ_FIELDS + [PointField(name=name, offset=12, datatype=PointField.FLOAT32, count=1)]
    return PointCloud2(header=header(t, frame), height=1, width=len(a), fields=fields, is_bigendian=False,
                       point_step=16, row_step=16 * len(a), data=a.tobytes(), is_dense=True)


def pointcloud_to_xyz(m: PointCloud2) -> np.ndarray:
    """x, y, z of a PointCloud2 whose first three fields are float32 x, y, z."""
    names = [f.name for f in m.fields[:3]]
    if names != ["x", "y", "z"] or any(f.datatype != PointField.FLOAT32 for f in m.fields[:3]):
        raise ValueError(f"expected float32 x, y, z fields, got {names}")
    raw = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
    return raw[:, :12].copy().view(np.float32).reshape(-1, 3)
