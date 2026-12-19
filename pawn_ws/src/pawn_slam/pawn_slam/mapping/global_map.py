"""One map from several drones: aligns their worlds (registration.py) and joins their points.

The global frame is the world of the first drone, the reference. A drone whose place relative to it is not known
yet (no overlap so far) is left out rather than drawn at a guessed place; it can also be connected through a third
drone. Alignments follow the newest samples, because every drone's own world drifts slowly.

Each drone's metres are its own estimate, several percent off, while their ratio is known well once the maps match.
The map therefore has one scale: the reference's, or with ``average_scale`` the mean of all drones' estimates weighted
by their uncertainty. :func:`rigid` gives the place of a drone's world without the scale, for TF."""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from ..common.align import Sim3
from ..common.transforms import Pose
from ..tracking.base import Features, Landmarks
from .cloud import crowded, voxel_downsample
from .registration import MIN_OBS, Alignment, Sample, align, see_same_place

KEEP_SAMPLES = 40


class GlobalMap:
    def __init__(self, drones: list[str], voxel: float = 0.05, keep_samples: int = KEEP_SAMPLES) -> None:
        if not drones or len(set(drones)) != len(drones):
            raise ValueError(f"need different drone names, got {drones}")
        self.drones, self.voxel = list(drones), voxel
        self._points: dict[str, Landmarks] = {}
        self._pairs: dict[tuple[str, str], deque[Sample]] = {
            (a, b): deque(maxlen=keep_samples) for i, a in enumerate(drones) for b in drones[i + 1:]}

    def set_points(self, drone: str, landmarks: Landmarks) -> None:
        """All of a drone's map points in its own world; replaces the earlier ones."""
        ok = landmarks.n_obs >= MIN_OBS
        self._points[drone] = Landmarks(landmarks.xyz[ok], landmarks.des[ok], landmarks.n_obs[ok])

    def add_keyframe(self, drone: str, features: Features, T_world_cam: Pose) -> list[str]:
        """A keyframe of ``drone`` with its camera pose in that drone's world. Returns the drones whose map it shows."""
        seen = []
        for other, points in self._points.items():
            if other == drone:
                continue
            s = see_same_place(points, features, T_world_cam, self._points.get(drone))
            if s is not None:
                seen.append(other)
                if (other, drone) in self._pairs:
                    self._pairs[other, drone].append(s)
                else:
                    self._pairs[drone, other].append(s.swapped())
        return seen

    def alignments(self) -> dict[tuple[str, str], Alignment]:
        """{(a, b): where b's world is in a's}, for the pairs that could be aligned."""
        out = {k: align(list(v)) for k, v in self._pairs.items()}
        return {k: v for k, v in out.items() if v is not None}

    def placed(self, average_scale: dict[str, float] | None = None) -> dict[str, Sim3]:
        """{drone: its world -> global}: the drones whose place is known, the reference with the identity.
        ``average_scale``: {drone: relative 1-sigma of its own scale}; then all are scaled alike, to the mean."""
        known = self.alignments()
        out = {self.drones[0]: Sim3.identity()}
        while True:
            # the best supported pair that connects one more drone
            new = [(x.n, a, b) for (a, b), x in known.items() if (a in out) != (b in out)]
            if not new:
                break
            _, a, b = max(new)
            if a in out:
                out[b] = out[a] @ known[a, b].a_b
            else:
                out[a] = out[b] @ known[a, b].a_b.inverse()
        if average_scale:
            w = {d: 1.0 / average_scale[d] ** 2 for d in out if average_scale.get(d, math.nan) > 0}
            if w:
                g = math.exp(-sum(w[d] * math.log(out[d].s) for d in w) / sum(w.values()))
                out = {d: Sim3(g, np.eye(3), np.zeros(3)) @ s for d, s in out.items()}
        return out

    def rigid(self, drone: str, placed: Sim3) -> Pose:
        """``placed`` without its scale, exact where the drone flew when it was matched."""
        centres = [x.centre_b for (a, b), x in self.alignments().items() if b == drone]
        centres += [x.a_b.points(x.centre_b)[0] for (a, b), x in self.alignments().items() if a == drone]
        c = np.mean(centres, axis=0) if centres else np.zeros(3)
        return Pose(placed.R, placed.points(c)[0] - placed.R @ c)

    def cloud(self, placed: dict[str, Sim3] | None = None) -> tuple[np.ndarray, np.ndarray]:
        """(N, 3) points in the global frame, one per voxel, without isolated ones; (N,) index of the drone that saw
        them (a fraction where several did)."""
        placed = self.placed() if placed is None else placed
        xyz, who = [np.empty((0, 3))], [np.empty(0)]
        for i, d in enumerate(self.drones):
            if d in placed and d in self._points:
                p = self._points[d].xyz
                xyz.append(placed[d].points(p))
                who.append(np.full(len(p), float(i)))
        xyz, who = np.concatenate(xyz), np.concatenate(who)
        ok = crowded(xyz, 0.25, 4)
        return voxel_downsample(xyz[ok], self.voxel, who[ok]) if ok.any() else (xyz[:0], who[:0])
