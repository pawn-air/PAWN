"""Pure-Python data models for PAWN Autopilot (REP-103 FLU coordinates in meters)."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


@dataclass(frozen=True)
class Vec3:
    x: float
    y: float
    z: float

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def scale(self, factor: float) -> "Vec3":
        return Vec3(self.x * factor, self.y * factor, self.z * factor)

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    def norm_xy(self) -> float:
        return math.hypot(self.x, self.y)

    def distance_to(self, other: "Vec3") -> float:
        return (self - other).norm()


@dataclass(frozen=True)
class Pose3D:
    position: Vec3
    yaw: float = 0.0  # radians, CCW around +Z (REP-103 FLU)


@dataclass(frozen=True)
class Frontier:
    position: Vec3
    cluster_size: int = 1


@dataclass(frozen=True)
class HazardZone:
    hazard_id: int
    hazard_type: str  # e.g. "FIRE", "SMOKE", "FALL_RISK", "CRACK", "HUMAN"
    position: Vec3
    radius: float  # exclusion buffer radius in meters
    severity: float = 5.0


@dataclass(frozen=True)
class ControlCommand:
    """Body-frame (FLU) velocity command in m/s and rad/s."""

    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    wz: float = 0.0

    @classmethod
    def hover(cls) -> "ControlCommand":
        return cls(0.0, 0.0, 0.0, 0.0)


class AutopilotMode(str, Enum):
    IDLE = "IDLE"
    EXPLORING = "EXPLORING"
    INSPECTING = "INSPECTING"
    RTH = "RTH"
    LANDED_HOME = "LANDED_HOME"
    MANUAL_OVERRIDE = "MANUAL_OVERRIDE"
    LOST_LOCALIZATION = "LOST_LOCALIZATION"


@dataclass(frozen=True)
class ActiveInspectionGoal:
    """Short-duration active inspection maneuver requested by vision."""

    action: str
    track_id: int = 0
    reason: str = ""
    priority: str = "MEDIUM"
    duration_sec: float = 2.0


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract FLU yaw (radians) from quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)
