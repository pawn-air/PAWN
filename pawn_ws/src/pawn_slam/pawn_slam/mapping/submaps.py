"""All maps of one drone, placed in that drone's world.

A monocular tracker starts a new map (own frame, own scale) when it gets lost for good. MetricFusion places the
current map in the drone's world; the maps before it stay where they were last placed. Maps that the tracker merged
into another one or dropped are removed here too."""
from __future__ import annotations

import numpy as np

from ..common.align import Sim3
from ..tracking.base import Landmarks


class DroneMap:
    def __init__(self) -> None:
        self._maps: dict[int, tuple[Landmarks, Sim3]] = {}

    def update(self, map_id: int, landmarks: Landmarks, placed: Sim3 | None, alive: list[int] | None = None) -> None:
        """The current map as it is now. ``placed``: map -> world, None while its scale is unknown (the map is then
        left out). ``alive``: the maps that still exist, None for all."""
        if alive is not None:
            self._maps = {k: v for k, v in self._maps.items() if k in alive or k == map_id}
        if placed is not None and len(landmarks):
            self._maps[map_id] = (landmarks, placed)

    def place(self, map_id: int, placed: Sim3 | None) -> None:
        """A better place for a map that is already here."""
        if placed is not None and map_id in self._maps:
            self._maps[map_id] = (self._maps[map_id][0], placed)

    @property
    def map_ids(self) -> list[int]:
        return sorted(self._maps)

    def landmarks(self) -> Landmarks:
        """Everything, in the drone's world (m)."""
        if not self._maps:
            return Landmarks.empty()
        maps = list(self._maps.values())
        return Landmarks(np.concatenate([s.points(lm.xyz) for lm, s in maps]),
                         np.concatenate([lm.des for lm, _ in maps]), np.concatenate([lm.n_obs for lm, _ in maps]))
