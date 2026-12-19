"""Live SLAM without ROS: images and telemetry in as they arrive, metric poses out.

    live = LiveSlam(tracker, mount)
    live.add_telemetry(t, state)             # the Tello state fields, at any time
    live.add_image(t, gray_or_bgr)           # tracks at once
    for out in live.poll(): ...              # poses whose telemetry has arrived

The same MetricFusion as offline (``offline/fuse.py``). An image waits for the telemetry recorded just after it
(~0.1 s at 10 Hz), so that both are compared at the same moment; if telemetry stops, for ``max_wait`` at most.
World: x = the heading at the first telemetry sample (so start it with the drone on the ground), z = height.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from ..common.align import Sim3
from ..common.transforms import Pose
from ..fusion.metric import FusedPose, MetricFusion
from ..mapping.submaps import DroneMap
from ..offline.fuse import TelemetrySampler
from ..offline.session import Telemetry
from ..tracking.base import Features, Landmarks, Tracker, TrackResult

FIELDS = ("roll", "pitch", "yaw", "vgx", "vgy", "vgz", "h")
OPTIONAL = "tof"        # a better height than h, if the drone sends it
KEEP_S = 4.0            # s of telemetry kept; the fusion looks back well under 1 s


@dataclass(frozen=True, eq=False)
class LiveOutput:
    image: np.ndarray
    result: TrackResult
    fused: FusedPose
    map_to_world: Sim3 | None           # places the current map in world; None while its scale is unknown
    landmarks: Landmarks | None         # the current map's points in its own frame, only with keyframes
    features: Features | None           # the image's keypoints, only with keyframes


class LiveSlam:
    def __init__(self, tracker: Tracker, mount: Pose, time_offset: float = 0.03, max_wait: float = 0.5) -> None:
        self.tracker, self.max_wait, self.time_offset = tracker, max_wait, time_offset
        self.fusion = MetricFusion(mount)
        self._tel: deque[tuple[float, ...]] = deque()
        self._yaw0: float | None = None
        self._sampler: TelemetrySampler | None = None
        self._pending: deque[tuple] = deque()       # (image, result, landmarks, alive maps, features)
        self.drone_map = DroneMap()                 # every map of this drone, in world
        self._last_image = -math.inf

    def add_telemetry(self, t: float, state: dict) -> bool:
        """False if the sample was not usable (a field missing or not a number, or not newer than the last)."""
        try:
            row = (float(t), *(float(state[k]) for k in FIELDS))
            tof = float(state.get(OPTIONAL, math.nan))
        except (KeyError, TypeError, ValueError):
            return False
        if not all(map(math.isfinite, row)) or (self._tel and row[0] <= self._tel[-1][0]):
            return False
        self._tel.append((*row, tof))
        while self._tel[0][0] < row[0] - KEEP_S:
            self._tel.popleft()
        if self._yaw0 is None:
            self._yaw0 = row[1 + FIELDS.index("yaw")]
        self._sampler = None                        # rebuilt when an image needs it
        return True

    def add_image(self, t: float, image: np.ndarray) -> TrackResult | None:
        """Tracks the image; None (ignored) if it is not newer than the last one."""
        if t <= self._last_image:
            return None
        self._last_image = t
        r = self.tracker.track(t, image)
        landmarks, alive = self.tracker.landmarks() if r.keyframe else (None, None)
        self._pending.append((image, r, landmarks, alive, self.tracker.features() if r.keyframe else None))
        return r

    def poll(self) -> list[LiveOutput]:
        out = []
        while self._pending:
            image, r, landmarks, alive, features = self._pending[0]
            have = self._tel[-1][0] if len(self._tel) > 1 else -math.inf      # two: to interpolate
            if have < r.t + self.time_offset and self._last_image - r.t < self.max_wait:
                break
            self._pending.popleft()
            fused = self.fusion.step(r, self._sample)
            placed = self.fusion.map_to_world(r)
            if landmarks is not None:
                self.drone_map.update(r.map_id, landmarks, placed, alive)
            self.drone_map.place(r.map_id, placed)
            out.append(LiveOutput(image, r, fused, placed, landmarks, features))
        return out

    def _sample(self, t: float):
        if len(self._tel) < 2:
            return None
        if self._sampler is None:
            a = np.array(self._tel)
            self._sampler = TelemetrySampler(Telemetry({k: a[:, i] for i, k in enumerate(("t", *FIELDS, OPTIONAL))}), self._yaw0,
                                             self.time_offset)
        return self._sampler(t)
