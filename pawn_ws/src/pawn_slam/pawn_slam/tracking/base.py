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


@dataclass(frozen=True, eq=False)
class Landmarks:
    """Map points with what is needed to recognise them from another camera."""
    xyz: np.ndarray                 # (N, 3) in the map frame
    des: np.ndarray = field(repr=False)      # (N, 32) uint8 ORB descriptors
    n_obs: np.ndarray = field(repr=False)    # (N,) keyframes that see the point

    def __len__(self) -> int:
        return len(self.xyz)

    @staticmethod
    def empty() -> Landmarks:
        return Landmarks(np.empty((0, 3)), np.empty((0, 32), np.uint8), np.empty(0, int))


@dataclass(frozen=True, eq=False)
class Features:
    """Keypoints of one image: undistorted normalised coordinates (x/z, y/z in camera_optical_frame) and ORB."""
    xn: np.ndarray                  # (N, 2)
    des: np.ndarray = field(repr=False)      # (N, 32) uint8

    def __len__(self) -> int:
        return len(self.xn)

    @staticmethod
    def empty() -> Features:
        return Features(np.empty((0, 2)), np.empty((0, 32), np.uint8))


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
        return self.landmarks()[0].xyz

    def landmarks(self) -> tuple[Landmarks, list[int] | None]:
        """The current map's points, and the ids of all maps that still exist (None: all of them). A map can
        disappear: merged into another one, or dropped."""
        return Landmarks.empty(), None

    def features(self) -> Features:
        """Keypoints of the last image, all of them (TrackResult.keypoints: only the matched ones)."""
        return Features.empty()

    def finish(self, results: list[TrackResult]) -> tuple[list[TrackResult], dict[int, Landmarks]]:
        """End of the sequence: the results with final poses (a SLAM system refines its past poses by bundle
        adjustment and loop closing) and the final points of every map. Default: unchanged, no points."""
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


def write_map(folder, landmarks: dict[int, Landmarks], keyframes: dict[float, Features]) -> None:
    """``landmarks.npz`` (every map's final points) and ``keyframes.npz`` (features by image time): what it takes to
    match this run against another one (offline/merge.py)."""
    lm = list(landmarks.values()) or [Landmarks.empty()]
    np.savez_compressed(folder / "landmarks.npz", xyz=np.concatenate([x.xyz for x in lm]),
                        des=np.concatenate([x.des for x in lm]), n_obs=np.concatenate([x.n_obs for x in lm]),
                        map_id=np.repeat(np.array(list(landmarks), int), [len(x) for x in landmarks.values()]))
    kf = list(keyframes.values()) or [Features.empty()]
    np.savez_compressed(folder / "keyframes.npz", t=np.array(list(keyframes), float),
                        n=np.array([len(x) for x in keyframes.values()], int),
                        xn=np.concatenate([x.xn for x in kf]), des=np.concatenate([x.des for x in kf]))


def read_map(folder) -> tuple[dict[int, Landmarks], dict[float, Features]]:
    a, k = np.load(folder / "landmarks.npz"), np.load(folder / "keyframes.npz")
    maps = {}
    for m in np.unique(a["map_id"]):
        i = a["map_id"] == m
        maps[int(m)] = Landmarks(a["xyz"][i], a["des"][i], a["n_obs"][i])
    end = np.cumsum(k["n"])
    xn, des = k["xn"], k["des"]
    return maps, {float(t): Features(xn[e - n:e], des[e - n:e]) for t, n, e in zip(k["t"], k["n"], end)}
