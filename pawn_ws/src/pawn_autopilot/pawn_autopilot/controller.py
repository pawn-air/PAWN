"""Autonomous exploration, obstacle avoidance, and Return-to-Home (RTH) controller.

Pure-Python state machine implementing FR-032 through FR-041 so it can be verified
in closed-loop simulations on macOS without ROS 2.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from pawn_autopilot.frontier_planner import FrontierPlanner, FrontierPlannerConfig
from pawn_autopilot.models import (
    AutopilotMode,
    ControlCommand,
    Frontier,
    HazardZone,
    Pose3D,
    Vec3,
    wrap_angle,
)
from pawn_autopilot.path_planner import PlannerConfig, VoxelPathPlanner


@dataclass
class AutopilotConfig:
    waypoint_tolerance_m: float = 0.30
    home_tolerance_m: float = 0.35
    max_speed_xy: float = 0.50
    max_speed_z: float = 0.35
    max_yaw_rate: float = 0.80
    kp_xy: float = 0.85
    kp_z: float = 0.90
    kp_yaw: float = 1.20
    repulsion_distance_m: float = 0.65
    repulsion_gain: float = 0.55
    pose_timeout_sec: float = 1.5
    low_battery_rth_pct: float = 20.0
    breadcrumb_spacing_m: float = 0.50
    max_no_frontier_cycles: int = 5


class AutopilotController:
    """High-level mission state machine + path follower + safety supervisor."""

    def __init__(
        self,
        config: AutopilotConfig | None = None,
        frontier_config: FrontierPlannerConfig | None = None,
        planner_config: PlannerConfig | None = None,
    ) -> None:
        self.config = config or AutopilotConfig()
        self.frontier_planner = FrontierPlanner(frontier_config)
        self.path_planner = VoxelPathPlanner(planner_config)

        self.mode: AutopilotMode = AutopilotMode.IDLE
        self.home_pose: Pose3D | None = None
        self.current_pose: Pose3D | None = None
        self.last_pose_time: float | None = None
        self.battery_pct: float | None = None

        self.active_path: list[Vec3] = []
        self.active_goal: Vec3 | None = None
        self.breadcrumbs: list[Vec3] = []
        self._frontiers: list[Frontier] = []
        self._hazards: list[HazardZone] = []
        self._closest_obstacle: Vec3 | None = None  # vector from drone to obstacle in world frame
        self._collision_warning: bool = False
        self._no_frontier_cycles: int = 0

    # --- State updates ---

    def update_pose(self, pose: Pose3D, now_sec: float) -> None:
        self.current_pose = pose
        self.last_pose_time = now_sec
        if self.home_pose is None:
            self.home_pose = pose
            self.breadcrumbs = [pose.position]
        elif not self.breadcrumbs or pose.position.distance_to(self.breadcrumbs[-1]) >= self.config.breadcrumb_spacing_m:
            self.breadcrumbs.append(pose.position)

        if self.mode == AutopilotMode.LOST_LOCALIZATION:
            self.mode = AutopilotMode.IDLE

    def update_battery(self, battery_pct: float) -> None:
        self.battery_pct = battery_pct
        if (
            self.mode == AutopilotMode.EXPLORING
            and battery_pct <= self.config.low_battery_rth_pct
        ):
            self.trigger_rth()

    def update_frontiers(self, frontiers: Sequence[Frontier]) -> None:
        self._frontiers = list(frontiers)

    def update_obstacles(self, points: Sequence[Vec3]) -> None:
        self.path_planner.update_obstacles(points)

    def update_hazards(self, hazards: Sequence[HazardZone]) -> None:
        self._hazards = list(hazards)
        self.path_planner.update_hazards(self._hazards)
        # Invalidate current path if a newly detected hazard intersects it
        if self.active_path and any(self.path_planner.is_point_blocked(p) for p in self.active_path[1:]):
            self.active_path = []

    def update_closest_obstacle(self, vector_world: Vec3 | None, collision_warning: bool) -> None:
        self._closest_obstacle = vector_world
        self._collision_warning = collision_warning

    # --- Operator / Mission triggers ---

    def start_exploration(self) -> bool:
        if self.current_pose is None:
            return False
        self.mode = AutopilotMode.EXPLORING
        self._no_frontier_cycles = 0
        self.active_path = []
        self.active_goal = None
        return True

    def trigger_rth(self) -> bool:
        if self.current_pose is None or self.home_pose is None:
            return False
        self.mode = AutopilotMode.RTH
        self.active_path = []
        self.active_goal = self.home_pose.position
        return True

    def manual_override(self) -> None:
        """FR-041: Immediately suspend autonomous control and hand back to operator."""
        self.mode = AutopilotMode.MANUAL_OVERRIDE
        self.active_path = []
        self.active_goal = None

    # --- Main control tick ---

    def step(self, now_sec: float) -> ControlCommand:
        """Run one control cycle and return a body-frame FLU ``ControlCommand``."""
        if self.mode in (AutopilotMode.IDLE, AutopilotMode.MANUAL_OVERRIDE, AutopilotMode.LANDED_HOME):
            return ControlCommand.hover()

        # FR-040: Suspend waypoints if localization is missing or stale
        if (
            self.current_pose is None
            or self.last_pose_time is None
            or (now_sec - self.last_pose_time) > self.config.pose_timeout_sec
        ):
            self.mode = AutopilotMode.LOST_LOCALIZATION
            self.active_path = []
            return ControlCommand.hover()

        if self.mode == AutopilotMode.EXPLORING:
            return self._step_explore()
        if self.mode == AutopilotMode.RTH:
            return self._step_rth()

        return ControlCommand.hover()

    def _step_explore(self) -> ControlCommand:
        assert self.current_pose is not None

        if not self.active_path:
            planned = self._plan_next_frontier()
            if not planned:
                self._no_frontier_cycles += 1
                if self._no_frontier_cycles >= self.config.max_no_frontier_cycles:
                    self.trigger_rth()
                return ControlCommand.hover()
            self._no_frontier_cycles = 0

        cmd, reached_goal = self._follow_active_path(self.config.waypoint_tolerance_m)
        if reached_goal and self.active_goal is not None:
            self.frontier_planner.mark_visited(self.active_goal)
            self.active_goal = None
            self.active_path = []
        return cmd

    def _step_rth(self) -> ControlCommand:
        assert self.current_pose is not None
        assert self.home_pose is not None

        if self.current_pose.position.distance_to(self.home_pose.position) <= self.config.home_tolerance_m:
            self.mode = AutopilotMode.LANDED_HOME
            self.active_path = []
            self.active_goal = None
            return ControlCommand.hover()

        if not self.active_path:
            path = self.path_planner.plan(self.current_pose.position, self.home_pose.position)
            if path is not None:
                self.active_path = path
            elif len(self.breadcrumbs) >= 2:
                # Fallback: reverse the previously flown safe corridor
                self.active_path = list(reversed(self.breadcrumbs))
            else:
                return ControlCommand.hover()

        cmd, reached = self._follow_active_path(self.config.home_tolerance_m)
        if reached:
            self.mode = AutopilotMode.LANDED_HOME
            self.active_path = []
            self.active_goal = None
            return ControlCommand.hover()
        return cmd

    def _plan_next_frontier(self) -> bool:
        assert self.current_pose is not None
        # Try up to 5 best frontiers in case one is unreachable due to obstacles
        for _ in range(5):
            candidate = self.frontier_planner.select_best(
                self.current_pose, self._frontiers, self._hazards
            )
            if candidate is None:
                return False
            path = self.path_planner.plan(self.current_pose.position, candidate.position)
            if path is not None and len(path) >= 2:
                self.active_goal = candidate.position
                self.active_path = path
                return True
            self.frontier_planner.mark_unreachable(candidate.position)
        return False

    def _follow_active_path(self, final_tol: float) -> tuple[ControlCommand, bool]:
        assert self.current_pose is not None
        pos = self.current_pose.position

        # Advance through waypoints already within tolerance
        while len(self.active_path) > 1 and pos.distance_to(self.active_path[0]) <= self.config.waypoint_tolerance_m:
            self.active_path.pop(0)

        if not self.active_path:
            return ControlCommand.hover(), True

        target = self.active_path[0]
        is_last = len(self.active_path) == 1
        tol = final_tol if is_last else self.config.waypoint_tolerance_m
        if pos.distance_to(target) <= tol:
            self.active_path.pop(0)
            if not self.active_path:
                return ControlCommand.hover(), True
            target = self.active_path[0]

        # World-frame desired velocity toward target
        err = target - pos
        vx_w = self.config.kp_xy * err.x
        vy_w = self.config.kp_xy * err.y
        vz_w = self.config.kp_z * err.z

        # Reactive repulsion from closest obstacle (world-frame vector pointing drone -> obstacle)
        if self._closest_obstacle is not None:
            obs_dist = self._closest_obstacle.norm()
            if 1e-4 < obs_dist < self.config.repulsion_distance_m:
                strength = self.config.repulsion_gain * (
                    1.0 - obs_dist / self.config.repulsion_distance_m
                )
                vx_w -= strength * (self._closest_obstacle.x / obs_dist)
                vy_w -= strength * (self._closest_obstacle.y / obs_dist)
                vz_w -= strength * (self._closest_obstacle.z / obs_dist)

        if self._collision_warning and self._closest_obstacle is None:
            return ControlCommand.hover(), False

        # Clamp XY and Z speeds
        xy_speed = math.hypot(vx_w, vy_w)
        if xy_speed > self.config.max_speed_xy:
            scale = self.config.max_speed_xy / xy_speed
            vx_w *= scale
            vy_w *= scale
        vz_w = max(-self.config.max_speed_z, min(self.config.max_speed_z, vz_w))

        # Rotate world-frame XY velocity into drone body-frame FLU
        yaw = self.current_pose.yaw
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        vx_body = cy * vx_w + sy * vy_w
        vy_body = -sy * vx_w + cy * vy_w

        # Yaw toward horizontal motion direction when far enough
        wz = 0.0
        if err.norm_xy() > 0.25:
            desired_yaw = math.atan2(err.y, err.x)
            yaw_err = wrap_angle(desired_yaw - yaw)
            wz = max(-self.config.max_yaw_rate, min(self.config.max_yaw_rate, self.config.kp_yaw * yaw_err))

        return ControlCommand(vx=vx_body, vy=vy_body, vz=vz_w, wz=wz), False
