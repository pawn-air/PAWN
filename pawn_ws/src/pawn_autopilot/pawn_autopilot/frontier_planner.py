"""Frontier scoring and selection for autonomous exploration (FR-033, FR-036)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence

from pawn_autopilot.models import Frontier, HazardZone, Pose3D, Vec3, wrap_angle


@dataclass
class FrontierPlannerConfig:
    min_distance_m: float = 0.45
    max_distance_m: float = 8.0
    min_altitude_m: float = 0.4
    max_altitude_m: float = 2.6
    visited_radius_m: float = 0.65
    distance_weight: float = 1.0
    heading_weight: float = 0.6
    altitude_weight: float = 0.4
    cluster_bonus_weight: float = 0.15


class FrontierPlanner:
    """Selects the next exploration frontier while excluding hazards and visited regions."""

    def __init__(self, config: FrontierPlannerConfig | None = None) -> None:
        self.config = config or FrontierPlannerConfig()
        self._visited: list[Vec3] = []
        self._blacklisted: list[Vec3] = []

    def mark_visited(self, point: Vec3) -> None:
        self._visited.append(point)

    def mark_unreachable(self, point: Vec3) -> None:
        self._blacklisted.append(point)

    def clear_history(self) -> None:
        self._visited.clear()
        self._blacklisted.clear()

    def _is_in_hazard(self, point: Vec3, hazards: Sequence[HazardZone]) -> bool:
        return any(point.distance_to(h.position) <= h.radius for h in hazards)

    def _is_suppressed(self, point: Vec3) -> bool:
        r = self.config.visited_radius_m
        return any(point.distance_to(p) <= r for p in self._visited) or any(
            point.distance_to(p) <= r for p in self._blacklisted
        )

    def select_best(
        self,
        pose: Pose3D,
        frontiers: Iterable[Frontier],
        hazards: Sequence[HazardZone] = (),
    ) -> Frontier | None:
        """Return the highest-utility valid frontier, or ``None`` if none remain."""
        cfg = self.config
        best: Frontier | None = None
        best_cost = float("inf")

        for f in frontiers:
            pos = f.position
            if not (cfg.min_altitude_m <= pos.z <= cfg.max_altitude_m):
                continue
            dist = pose.position.distance_to(pos)
            if dist < cfg.min_distance_m or dist > cfg.max_distance_m:
                continue
            if self._is_in_hazard(pos, hazards):
                continue
            if self._is_suppressed(pos):
                continue

            dx = pos.x - pose.position.x
            dy = pos.y - pose.position.y
            bearing = math.atan2(dy, dx)
            heading_err = abs(wrap_angle(bearing - pose.yaw))
            alt_delta = abs(pos.z - pose.position.z)

            cost = (
                cfg.distance_weight * dist
                + cfg.heading_weight * heading_err
                + cfg.altitude_weight * alt_delta
                - cfg.cluster_bonus_weight * math.log1p(max(1, f.cluster_size))
            )
            if cost < best_cost:
                best_cost = cost
                best = f

        return best
