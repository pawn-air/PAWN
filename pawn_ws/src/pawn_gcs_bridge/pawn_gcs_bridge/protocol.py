"""Pure-Python protocol conversions between pawn_gcs (DJI Tello) and ROS 2 (REP-103 FLU).

This module has zero ROS 2 dependencies so it can be unit-tested natively on macOS/Linux.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Any, Mapping

VIDEO_HEADER_FORMAT = "<Id"  # uint32 frame_id, float64 unix_ms (12 bytes)
VIDEO_HEADER_SIZE = struct.calcsize(VIDEO_HEADER_FORMAT)

# Tello accelerometer values (agx, agy, agz) are reported in milli-g (1000 ~= 9.80665 m/s^2).
MILLI_G_TO_MPS2 = 9.80665 / 1000.0


@dataclass(frozen=True)
class VideoPacket:
    frame_id: int
    unix_ms: float
    jpeg_bytes: bytes

    @property
    def stamp_sec(self) -> int:
        return int(self.unix_ms // 1000.0)

    @property
    def stamp_nanosec(self) -> int:
        rem_ms = self.unix_ms - (self.stamp_sec * 1000.0)
        return max(0, min(999_999_999, int(round(rem_ms * 1_000_000.0))))


@dataclass(frozen=True)
class ImuSample:
    """REP-103 FLU orientation quaternion (x, y, z, w) and linear acceleration (m/s^2)."""

    qx: float
    qy: float
    qz: float
    qw: float
    ax: float
    ay: float
    az: float
    battery_pct: float
    height_m: float
    tof_m: float


def parse_video_packet(payload: bytes) -> VideoPacket:
    """Parse a binary frame from ``/ws/video/{id}`` (12-byte little-endian header + JPEG)."""
    if len(payload) <= VIDEO_HEADER_SIZE:
        raise ValueError(
            f"Video packet too short: expected >{VIDEO_HEADER_SIZE} bytes, got {len(payload)}"
        )
    frame_id, unix_ms = struct.unpack(VIDEO_HEADER_FORMAT, payload[:VIDEO_HEADER_SIZE])
    jpeg_bytes = payload[VIDEO_HEADER_SIZE:]
    return VideoPacket(frame_id=frame_id, unix_ms=unix_ms, jpeg_bytes=jpeg_bytes)


def euler_rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert intrinsic ZYX (yaw, pitch, roll) in radians to quaternion (x, y, z, w)."""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def _float(state: Mapping[str, Any], key: str, default: float = 0.0) -> float:
    raw = state.get(key, default)
    try:
        return float(raw)
    except (TypeError, ValueError):
        return default


def tello_state_to_imu(state: Mapping[str, Any]) -> ImuSample:
    """Convert a parsed pawn_gcs Tello state dict into REP-103 FLU IMU measurements.

    Tello SDK reports attitude in aircraft convention (NED-like: +roll right, +pitch nose up/down,
    +yaw clockwise) in degrees and acceleration in milli-g. We convert to REP-103 FLU:
      +X forward, +Y left, +Z up, +yaw counter-clockwise.
    """
    roll_rad = math.radians(_float(state, "roll"))
    pitch_rad = math.radians(-_float(state, "pitch"))
    yaw_rad = math.radians(-_float(state, "yaw"))
    qx, qy, qz, qw = euler_rpy_to_quaternion(roll_rad, pitch_rad, yaw_rad)

    ax = _float(state, "agx") * MILLI_G_TO_MPS2
    ay = -_float(state, "agy") * MILLI_G_TO_MPS2
    az = -_float(state, "agz") * MILLI_G_TO_MPS2

    battery_pct = _float(state, "bat", -1.0)
    height_m = _float(state, "h", 0.0) / 100.0
    tof_m = _float(state, "tof", 0.0) / 100.0

    return ImuSample(
        qx=qx,
        qy=qy,
        qz=qz,
        qw=qw,
        ax=ax,
        ay=ay,
        az=az,
        battery_pct=battery_pct,
        height_m=height_m,
        tof_m=tof_m,
    )


def _scale_axis(value: float, max_value: float, stick_limit: int, deadband: float) -> int:
    if max_value <= 0.0 or abs(value) < deadband:
        return 0
    norm = max(-1.0, min(1.0, value / max_value))
    return int(round(norm * stick_limit))


def twist_to_rc(
    vx: float,
    vy: float,
    vz: float,
    wz: float,
    *,
    max_speed_xy: float = 0.6,
    max_speed_z: float = 0.4,
    max_yaw_rate: float = 1.0,
    stick_limit: int = 50,
    linear_deadband: float = 0.02,
    yaw_deadband: float = 0.03,
) -> list[int]:
    """Map REP-103 FLU Twist (m/s, rad/s) to Tello RC sticks ``[lr, fb, ud, yaw]``.

    Sign conventions:
      - ``+vx`` (forward)        -> ``+fb``
      - ``+vy`` (left)           -> ``-lr`` (Tello ``+lr`` moves right)
      - ``+vz`` (up)             -> ``+ud``
      - ``+wz`` (CCW yaw)        -> ``-yaw`` (Tello ``+yaw`` rotates CW)
    """
    limit = max(0, min(100, int(stick_limit)))
    lr = _scale_axis(-vy, max_speed_xy, limit, linear_deadband)
    fb = _scale_axis(vx, max_speed_xy, limit, linear_deadband)
    ud = _scale_axis(vz, max_speed_z, limit, linear_deadband)
    yaw = _scale_axis(-wz, max_yaw_rate, limit, yaw_deadband)
    return [lr, fb, ud, yaw]
