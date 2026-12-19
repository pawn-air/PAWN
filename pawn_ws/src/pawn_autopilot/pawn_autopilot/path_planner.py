"""3D voxel A* path planner with obstacle inflation, hazard exclusion, and path smoothing."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Iterable, Sequence

from pawn_autopilot.models import HazardZone, Vec3

VoxelKey = tuple[int, int, int]

# 26-connected 3D neighbor offsets with step costs
_NEIGHBORS_26: list[tuple[int, int, int, float]] = [
    (dx, dy, dz, math.sqrt(dx * dx + dy * dy + dz * dz))
    for dx in (-1, 0, 1)
    for dy in (-1, 0, 1)
    for dz in (-1, 0, 1)
    if not (dx == 0 and dy == 0 and dz == 0)
]


@dataclass
class PlannerConfig:
    resolution_m: float = 0.25
    robot_radius_m: float = 0.35
    min_altitude_m: float = 0.35
    max_altitude_m: float = 2.8
    max_expansions: int = 8000
    margin_m: float = 1.5


class VoxelPathPlanner:
    """Obstacle- and hazard-aware 3D A* planner (FR-034, FR-035, FR-036, FR-038)."""

    def __init__(self, config: PlannerConfig | None = None) -> None:
        self.config = config or PlannerConfig()
        self._occupied: set[VoxelKey] = set()
        self._hazards: list[HazardZone] = []

    def world_to_voxel(self, p: Vec3) -> VoxelKey:
        res = self.config.resolution_m
        return (int(math.floor(p.x / res)), int(math.floor(p.y / res)), int(math.floor(p.z / res)))

    def voxel_to_world(self, key: VoxelKey) -> Vec3:
        res = self.config.resolution_m
        return Vec3((key[0] + 0.5) * res, (key[1] + 0.5) * res, (key[2] + 0.5) * res)

    def update_obstacles(self, points: Iterable[Vec3]) -> None:
        """Replace occupied voxel set from obstacle point cloud (with robot-radius inflation)."""
        res = self.config.resolution_m
        inflate_cells = max(0, int(math.ceil(self.config.robot_radius_m / res)))
        raw_voxels = {self.world_to_voxel(p) for p in points}

        if inflate_cells == 0:
            self._occupied = raw_voxels
            return

        inflated: set[VoxelKey] = set()
        r2 = (self.config.robot_radius_m / res) ** 2
        offsets = [
            (dx, dy, dz)
            for dx in range(-inflate_cells, inflate_cells + 1)
            for dy in range(-inflate_cells, inflate_cells + 1)
            for dz in range(-inflate_cells, inflate_cells + 1)
            if (dx * dx + dy * dy + dz * dz) <= r2 + 1e-6
        ]
        for vx, vy, vz in raw_voxels:
            for dx, dy, dz in offsets:
                inflated.add((vx + dx, vy + dy, vz + dz))
        self._occupied = inflated

    def update_hazards(self, hazards: Sequence[HazardZone]) -> None:
        self._hazards = list(hazards)

    def is_point_blocked(self, point: Vec3) -> bool:
        if not (self.config.min_altitude_m <= point.z <= self.config.max_altitude_m):
            return True
        if self.world_to_voxel(point) in self._occupied:
            return True
        for h in self._hazards:
            if point.distance_to(h.position) <= (h.radius + self.config.robot_radius_m):
                return True
        return False

    def is_voxel_blocked(self, key: VoxelKey) -> bool:
        if key in self._occupied:
            return True
        return self.is_point_blocked(self.voxel_to_world(key))

    def has_line_of_sight(self, a: Vec3, b: Vec3) -> bool:
        dist = a.distance_to(b)
        if dist < 1e-6:
            return True
        steps = max(2, int(math.ceil(dist / (self.config.resolution_m * 0.5))))
        for i in range(1, steps):
            t = i / steps
            p = Vec3(
                a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t,
            )
            if self.is_point_blocked(p):
                return False
        return True

    def smooth_path(self, waypoints: list[Vec3]) -> list[Vec3]:
        if len(waypoints) <= 2:
            return waypoints
        smoothed = [waypoints[0]]
        idx = 0
        while idx < len(waypoints) - 1:
            farthest = idx + 1
            for j in range(len(waypoints) - 1, idx + 1, -1):
                if self.has_line_of_sight(waypoints[idx], waypoints[j]):
                    farthest = j
                    break
            smoothed.append(waypoints[farthest])
            idx = farthest
        return smoothed

    def plan(self, start: Vec3, goal: Vec3) -> list[Vec3] | None:
        """Compute a collision-free 3D path from ``start`` to ``goal``, or ``None``."""
        start_key = self.world_to_voxel(start)
        goal_key = self.world_to_voxel(goal)

        if start_key == goal_key:
            return [start, goal]
        if self.is_voxel_blocked(goal_key):
            return None

        # Bounding box around start & goal to prevent runaway search in open space
        res = self.config.resolution_m
        pad = int(math.ceil(self.config.margin_m / res))
        min_x = min(start_key[0], goal_key[0]) - pad
        max_x = max(start_key[0], goal_key[0]) + pad
        min_y = min(start_key[1], goal_key[1]) - pad
        max_y = max(start_key[1], goal_key[1]) + pad
        min_z = int(math.floor(self.config.min_altitude_m / res))
        max_z = int(math.ceil(self.config.max_altitude_m / res))

        def heuristic(a: VoxelKey, b: VoxelKey) -> float:
            return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

        open_heap: list[tuple[float, float, VoxelKey]] = [(heuristic(start_key, goal_key), 0.0, start_key)]
        came_from: dict[VoxelKey, VoxelKey] = {}
        g_score: dict[VoxelKey, float] = {start_key: 0.0}
        closed: set[VoxelKey] = set()
        expansions = 0

        while open_heap and expansions < self.config.max_expansions:
            _, current_g, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if current == goal_key:
                raw_keys = [current]
                while current in came_from:
                    current = came_from[current]
                    raw_keys.append(current)
                raw_keys.reverse()
                world_pts = [start] + [self.voxel_to_world(k) for k in raw_keys[1:-1]] + [goal]
                return self.smooth_path(world_pts)

            closed.add(current)
            expansions += 1

            cx, cy, cz = current
            for dx, dy, dz, step_cost in _NEIGHBORS_26:
                nx, ny, nz = cx + dx, cy + dy, cz + dz
                if not (min_x <= nx <= max_x and min_y <= ny <= max_y and min_z <= nz <= max_z):
                    continue
                nxt = (nx, ny, nz)
                if nxt in closed:
                    continue
                if nxt != start_key and self.is_voxel_blocked(nxt):
                    continue

                tentative_g = current_g + step_cost
                if tentative_g < g_score.get(nxt, float("inf")):
                    came_from[nxt] = current
                    g_score[nxt] = tentative_g
                    f_score = tentative_g + heuristic(nxt, goal_key)
                    heapq.heappush(open_heap, (f_score, tentative_g, nxt))

        return None
