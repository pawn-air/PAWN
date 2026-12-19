"""Synthetic test data: a textured box room rendered by ray casting through the calibrated camera model.

Ground truth for every tracker test without flying. The world frame is FLU (x forward, y left, z up, m) with
the floor at z = 0. Every pixel's ray comes from ``PinholeCamera.unproject``, so the images carry the lens
distortion of the camera model; the texture is procedural (seeded) with enough corners for ORB.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose, base_to_optical, rot_from_rpy

# for the face on axis a, the texture spans the two other axes (u, v)
_UV_AXES = {0: (1, 2), 1: (0, 2), 2: (0, 1)}


def _texture(w: int, h: int, rng: np.random.Generator, px_per_m: float) -> np.ndarray:
    """Gray texture: smooth blotches, random boxes/discs/lines at 4..40 cm, fine grain."""
    low = rng.uniform(70, 190, (max(2, h // 60), max(2, w // 60))).astype(np.float32)
    img = cv2.resize(low, (w, h), interpolation=cv2.INTER_CUBIC)
    area = (w / px_per_m) * (h / px_per_m)
    for _ in range(int(30 * area)):
        s = rng.uniform(0.04, 0.4) * px_per_m
        x, y = rng.uniform(0, w), rng.uniform(0, h)
        g = float(rng.uniform(0, 255))
        kind = rng.integers(3)
        if kind == 0:
            cv2.rectangle(img, (int(x), int(y)), (int(x + s), int(y + s * rng.uniform(0.3, 1.5))), g, -1)
        elif kind == 1:
            cv2.circle(img, (int(x), int(y)), int(s / 2), g, -1)
        else:
            a = rng.uniform(0, math.pi)
            cv2.line(img, (int(x), int(y)), (int(x + s * math.cos(a)), int(y + s * math.sin(a))), g,
                     max(1, int(s / 12)))
    img += rng.normal(0, 6, img.shape).astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 0.8)
    return np.clip(img, 0, 255).astype(np.uint8)


@dataclass
class Room:
    lo: tuple = (-1.5, -3.0, 0.0)
    hi: tuple = (6.0, 3.0, 3.0)
    px_per_m: float = 120.0
    seed: int = 0
    _atlas: np.ndarray = field(init=False, repr=False)
    _rays: dict = field(init=False, repr=False, default_factory=dict)

    def __post_init__(self) -> None:
        self.lo_a, self.hi_a = np.array(self.lo, float), np.array(self.hi, float)
        if np.any(self.hi_a <= self.lo_a):
            raise ValueError("room: hi must exceed lo on every axis")
        rng = np.random.default_rng(self.seed)
        tex, self._off, self._rows = [], np.zeros(6), np.zeros(6)
        row = 0
        sizes = (self.hi_a - self.lo_a) * self.px_per_m
        width = int(math.ceil(max(sizes[_UV_AXES[a][0]] for a in range(3))))
        for f in range(6):
            u_ax, v_ax = _UV_AXES[f // 2]
            w, h = int(math.ceil(sizes[u_ax])), int(math.ceil(sizes[v_ax]))
            t = np.zeros((h, width), np.uint8)
            t[:, :w] = _texture(w, h, rng, self.px_per_m)
            tex.append(t)
            self._off[f], self._rows[f] = row, h
            row += h
        self._atlas = np.vstack(tex)
        self._u_ax = np.array([_UV_AXES[f // 2][0] for f in range(6)])
        self._v_ax = np.array([_UV_AXES[f // 2][1] for f in range(6)])

    def contains(self, p, margin: float = 0.05) -> bool:
        p = np.asarray(p, float)
        return bool(np.all(p > self.lo_a + margin) and np.all(p < self.hi_a - margin))

    def _camera_rays(self, cam: PinholeCamera) -> np.ndarray:
        key = (cam.width, cam.height, cam.K.tobytes(), cam.D.tobytes())
        if key not in self._rays:
            u, v = np.meshgrid(np.arange(cam.width, dtype=float), np.arange(cam.height, dtype=float))
            self._rays[key] = cam.unproject(np.stack([u.ravel(), v.ravel()], 1))
        return self._rays[key]

    def render(self, cam: PinholeCamera, T_world_cam: Pose) -> tuple[np.ndarray, np.ndarray]:
        """Gray image (H, W) uint8 and depth along the optical axis (H, W) float32, m."""
        o = T_world_cam.t
        if not self.contains(o, 0.0):
            raise ValueError(f"camera at {o} is outside the room")
        rays = self._camera_rays(cam)
        d = rays @ T_world_cam.R.T
        with np.errstate(divide="ignore", invalid="ignore"):
            s_ax = (np.where(d > 0, self.hi_a, self.lo_a) - o) / d
        s_ax[~np.isfinite(s_ax) | (s_ax <= 0)] = np.inf
        ax = np.argmin(s_ax, axis=1)
        idx = np.arange(len(d))
        s = s_ax[idx, ax]
        p = o + s[:, None] * d
        face = 2 * ax + (d[idx, ax] > 0)
        ua, va = self._u_ax[face], self._v_ax[face]
        u = (p[idx, ua] - self.lo_a[ua]) * self.px_per_m
        v = np.clip((p[idx, va] - self.lo_a[va]) * self.px_per_m, 0, self._rows[face] - 1) + self._off[face]
        shape = (cam.height, cam.width)
        img = cv2.remap(self._atlas, u.reshape(shape).astype(np.float32), v.reshape(shape).astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        depth = (s * rays[:, 2]).reshape(shape).astype(np.float32)
        return img, depth


# ------------------------------------------------------------------ trajectories
def _smooth(a: float) -> float:
    return 0.5 - 0.5 * math.cos(math.pi * min(max(a, 0.0), 1.0))


def waypoint_trajectory(waypoints: list[tuple[float, float, float, float, float]], fps: float,
                        wobble_deg: float = 1.5) -> list[tuple[float, Pose]]:
    """waypoints: (duration s, x, y, z, yaw deg) reached at the end of each leg, smooth start/stop.
    The first entry is the start (duration ignored). Small roll/pitch wobble like a hovering drone.
    Returns [(t, T_world_base)] at ``fps``."""
    times, out = [0.0], []
    for w in waypoints[1:]:
        times.append(times[-1] + w[0])
    n = int(round(times[-1] * fps)) + 1
    for k in range(n):
        t = k / fps
        i = min(max(np.searchsorted(times, t, side="right") - 1, 0), len(waypoints) - 2)
        a = _smooth((t - times[i]) / (times[i + 1] - times[i]))
        p0, p1 = np.array(waypoints[i][1:4]), np.array(waypoints[i + 1][1:4])
        y0, y1 = waypoints[i][4], waypoints[i + 1][4]
        pos = p0 + a * (p1 - p0)
        yaw = math.radians(y0 + a * (y1 - y0))
        roll = math.radians(wobble_deg * math.sin(2 * math.pi * 0.37 * t))
        pitch = math.radians(wobble_deg * math.sin(2 * math.pi * 0.23 * t + 1.0))
        out.append((t, Pose(rot_from_rpy(roll, pitch, yaw), pos)))
    return out


def forward_back(fps: float = 15.0) -> list[tuple[float, Pose]]:
    """Like the tape flights: 3 m forward at 1 m height, a little sideways drift, back."""
    return waypoint_trajectory([(0, 0, 0, 1.0, 0), (6, 3.0, -0.3, 1.0, 0), (1, 3.0, -0.3, 1.1, 0),
                                (6, 0.2, 0.0, 1.0, 0)], fps)


def square(fps: float = 15.0) -> list[tuple[float, Pose]]:
    """Forward, turn left, forward, turn left...: rotations in place, the hard case for monocular VO."""
    return waypoint_trajectory([(0, 0, 0, 1.0, 0), (5, 2.5, 0, 1.0, 0), (4, 2.5, 0, 1.0, 90),
                                (4, 2.5, 2.0, 1.2, 90), (4, 2.5, 2.0, 1.2, 180), (5, 0.0, 2.0, 1.0, 180)], fps)


TRAJECTORIES = {"forward_back": forward_back, "square": square}


def parse_sequence(spec: str) -> tuple[str, Pose]:
    """``kind`` or ``kind@x,y,yaw_deg`` (where in the room the drone takes off) -> kind, T_room_start."""
    kind, _, at = spec.partition("@")
    x, y, yaw = (float(v) for v in at.split(",")) if at else (0.0, 0.0, 0.0)
    if kind not in TRAJECTORIES:
        raise ValueError(f"unknown synthetic sequence {kind!r}, one of {sorted(TRAJECTORIES)}")
    return kind, Pose(rot_from_rpy(0, 0, math.radians(yaw)), [x, y, 0.0])


@dataclass
class SyntheticSequence:
    room: Room
    cam: PinholeCamera
    T_base_cam: Pose
    trajectory: list            # [(t, T_world_base)], world: where this drone took off
    T_room_world: Pose = field(default_factory=Pose.identity)

    @classmethod
    def make(cls, cam: PinholeCamera, kind: str = "forward_back", fps: float = 15.0, room: Room | None = None,
             T_base_cam: Pose | None = None) -> SyntheticSequence:
        name, start = parse_sequence(kind)
        return cls(room or Room(), cam, T_base_cam or base_to_optical(11.6, (0.037, 0.0, 0.0)),
                   TRAJECTORIES[name](fps), start)

    def __len__(self) -> int:
        return len(self.trajectory)

    def T_world_cam(self, i: int) -> Pose:
        return self.trajectory[i][1] @ self.T_base_cam

    def frames(self):
        """(t, gray image) in order."""
        for i, (t, _) in enumerate(self.trajectory):
            yield t, self.room.render(self.cam, self.T_room_world @ self.T_world_cam(i))[0]
