"""Common interface of every visual tracker (reference VO, ORB-SLAM3 backend, ...).

A tracker eats images in time order and returns, per image, the pose of ``camera_optical_frame`` in the
tracker's own ``map`` frame. For a monocular tracker that frame is arbitrary (usually the first keyframe's
camera), its scale is arbitrary and it is not gravity aligned: phase 3 ties it to the metric, gravity-aligned
world with the telemetry. After a reset (tracking lost, re-initialisation) a new map starts with its own frame
and scale: ``map_id`` tells the segments apart.
"""
from __future__ import annotations

import csv
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Iterable

import numpy as np

from ..common.transforms import Pose


class TrackState(Enum):
    INITIALIZING = "initializing"   # no map yet (monocular: waiting for enough parallax)
    OK = "ok"
    LOST = "lost"                   # had a map, could not localise this image


@dataclass(frozen=True, eq=False)
class TrackResult:
    t: float
    state: TrackState
    T_map_cam: Pose | None          # camera_optical_frame in the map frame; None unless state is OK
    map_id: int = 0                 # increments on every new map
    keyframe: bool = False          # this image became a keyframe
    n_inliers: int = 0              # map points supporting the pose
    keypoints: np.ndarray | None = field(default=None, repr=False)   # (N, 2) pixels of the inliers, for drawing


class Tracker(ABC):
    name = "tracker"
    idle_s = 0.0        # seconds track() spent waiting (e.g. for the recorded frame rate), not working

    @abstractmethod
    def track(self, t: float, image: np.ndarray) -> TrackResult:
        """One image (BGR or gray), times strictly increasing."""

    @abstractmethod
    def reset(self) -> None:
        """Forget everything; the next image starts a new map."""

    def map_points(self) -> np.ndarray:
        """Current map points in the map frame, (N, 3). Empty if the tracker does not expose them."""
        return np.empty((0, 3))

    def finish(self, results: list[TrackResult]) -> tuple[list[TrackResult], dict[int, np.ndarray]]:
        """End of the sequence: the results with final poses (a SLAM system refines its past poses by bundle
        adjustment and loop closing) and the final points of every map, {map_id: (N, 3)}. Default: unchanged."""
        return results, {}

    def close(self) -> None:
        """Release resources (processes, threads)."""

    def __enter__(self):
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def run(tracker: Tracker, frames: Iterable[tuple[float, np.ndarray]]) -> list[TrackResult]:
    return [tracker.track(t, img) for t, img in frames]


def segments(results: list[TrackResult]) -> dict[int, tuple[np.ndarray, list[Pose]]]:
    """Tracked poses grouped by map: {map_id: (times, T_map_cam poses)}; only OK results."""
    out: dict[int, tuple[list, list]] = {}
    for r in results:
        if r.state is TrackState.OK and r.T_map_cam is not None:
            ts, ps = out.setdefault(r.map_id, ([], []))
            ts.append(r.t)
            ps.append(r.T_map_cam)
    return {k: (np.array(ts), ps) for k, (ts, ps) in out.items()}


_CSV = ["t", "state", "map_id", "keyframe", "n_inliers", "tx", "ty", "tz", "qx", "qy", "qz", "qw"]


def write_results(path, results: list[TrackResult]) -> None:
    """Every result as CSV, also the images without a pose (empty pose columns). Keypoints are not stored."""
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(_CSV)
        for r in results:
            pose = [""] * 7 if r.T_map_cam is None else [f"{v:.9g}" for v in (*r.T_map_cam.t, *r.T_map_cam.quat)]
            w.writerow([f"{r.t:.6f}", r.state.value, r.map_id, int(r.keyframe), r.n_inliers, *pose])


def read_results(path) -> list[TrackResult]:
    out = []
    with open(path, newline="", encoding="utf-8") as f:
        for d in csv.DictReader(f):
            T = None if d["tx"] == "" else Pose.from_quat([float(d[k]) for k in ("tx", "ty", "tz")],
                                                          [float(d[k]) for k in ("qx", "qy", "qz", "qw")])
            out.append(TrackResult(float(d["t"]), TrackState(d["state"]), T, int(d["map_id"]), d["keyframe"] == "1",
                                   int(d["n_inliers"])))
    return out
