"""Autonomous exploration, obstacle avoidance, and Return-to-Home (RTH) controller.

Pure-Python state machine implementing FR-032 through FR-041 so it can be verified
in closed-loop simulations on macOS without ROS 2.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Sequence

from pawn_autopilot.frontier_planner import FrontierPlanner, FrontierPlannerConfig
from pawn_autopilot.models import (
    ActiveInspectionGoal,
    AutopilotMode,
    ControlCommand,
    Frontier,
    HazardZone,
    Pose3D,
    Vec3,
    wrap_angle,
)
from pawn_autopilot.path_planner import PlannerConfig, VoxelPathPlanner

_INSPECTION_PRIORITY_RANK: dict[str, int] = {
    "CRITICAL": 3,
    "HIGH": 2,
    "MEDIUM": 1,
    "LOW": 0,
}


def parse_active_inspection_goals_json(raw: str) -> list[ActiveInspectionGoal]:
    """Parse active inspection goals JSON from dict wrapper, list, or single dict."""
    if not isinstance(raw, str) or not raw.strip():
        return []
    try:
        payload = json.loads(raw)
    except (TypeError, ValueError):
        return []

    if isinstance(payload, dict):
        if "goals" in payload:
            raw_items = payload["goals"]
            if not isinstance(raw_items, list):
                return []
        else:
            raw_items = [payload]
    elif isinstance(payload, list):
        raw_items = payload
    else:
        return []

    goals: list[ActiveInspectionGoal] = []
    for item in raw_items:
        if not isinstance(item, dict):
            continue
        action = item.get("action")
        if not isinstance(action, str) or not action.strip():
            continue
        try:
            raw_track_id = item.get("track_id", item.get("target_track_id", 0))
            track_id = int(0 if raw_track_id is None else raw_track_id)
            raw_duration = item.get("duration_sec", 2.0)
            duration_sec = float(2.0 if raw_duration is None else raw_duration)
            if not math.isfinite(duration_sec):
                continue
        except (TypeError, ValueError):
            continue
        reason_val = item.get("reason", "")
        reason = "" if reason_val is None else str(reason_val)
        priority_val = item.get("priority", "MEDIUM")
        priority = "MEDIUM" if priority_val is None else str(priority_val).upper()
        goals.append(
            ActiveInspectionGoal(
                action=action.strip(),
                track_id=track_id,
                reason=reason,
                priority=priority,
                duration_sec=duration_sec,
            )
        )
    return goals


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
    auto_takeoff_on_explore: bool = False
    auto_land_on_rth: bool = False
    takeoff_wait_sec: float = 2.5
    inspection_step_back_speed: float = 0.25
    inspection_orbit_speed: float = 0.25
    inspection_yaw_rate: float = 0.35
    inspection_duration_sec: float = 2.0
    inspection_cooldown_sec: float = 8.0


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

        self.is_airborne: bool = False
        self._pending_commands: list[str] = []
        self._takeoff_wait_until: float | None = None
        self._takeoff_wait_pending: bool = False
        self._active_inspection: ActiveInspectionGoal | None = None
        self._inspection_deadline: float | None = None
        self._last_inspection_end_time: float | None = None

    def set_airborne(self, airborne: bool) -> None:
        self.is_airborne = bool(airborne)

    def pop_pending_commands(self) -> list[str]:
        commands = list(self._pending_commands)
        self._pending_commands.clear()
        return commands

    def _clear_inspection(self, ended_at_sec: float | None = None) -> None:
        self._active_inspection = None
        self._inspection_deadline = None
        if ended_at_sec is not None:
            self._last_inspection_end_time = ended_at_sec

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
            self.mode in (AutopilotMode.EXPLORING, AutopilotMode.INSPECTING)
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

    def update_active_inspection_goals(
        self, goals: Sequence[ActiveInspectionGoal], now_sec: float
    ) -> bool:
        """Activate the highest-priority inspection maneuver if in EXPLORING and off cooldown."""
        if not goals:
            return False
        if self.mode != AutopilotMode.EXPLORING or self._collision_warning:
            return False
        if (
            self._last_inspection_end_time is not None
            and (now_sec - self._last_inspection_end_time) < self.config.inspection_cooldown_sec
        ):
            return False

        best_goal = max(
            goals,
            key=lambda goal: _INSPECTION_PRIORITY_RANK.get(goal.priority.upper(), -1),
        )
        duration = (
            best_goal.duration_sec
            if best_goal.duration_sec > 0.0
            else self.config.inspection_duration_sec
        )
        self._active_inspection = best_goal
        self._inspection_deadline = now_sec + duration
        self.mode = AutopilotMode.INSPECTING
        return True

    # --- Operator / Mission triggers ---

    def start_exploration(self, now_sec: float | None = None) -> bool:
        if self.current_pose is None:
            return False
        self._clear_inspection()
        self.mode = AutopilotMode.EXPLORING
        self._no_frontier_cycles = 0
        self.active_path = []
        self.active_goal = None
        if self.config.auto_takeoff_on_explore and not self.is_airborne:
            self._pending_commands.append("takeoff")
            self.is_airborne = True
            if self.config.takeoff_wait_sec > 0.0:
                if now_sec is not None:
                    self._takeoff_wait_until = now_sec + self.config.takeoff_wait_sec
                    self._takeoff_wait_pending = False
                else:
                    self._takeoff_wait_until = None
                    self._takeoff_wait_pending = True
            else:
                self._takeoff_wait_until = None
                self._takeoff_wait_pending = False
        else:
            self._takeoff_wait_until = None
            self._takeoff_wait_pending = False
        return True

    def trigger_rth(self) -> bool:
        if self.current_pose is None or self.home_pose is None:
            return False
        self._clear_inspection()
        self._takeoff_wait_until = None
        self._takeoff_wait_pending = False
        self.mode = AutopilotMode.RTH
        self.active_path = []
        self.active_goal = self.home_pose.position
        return True

    def manual_override(self) -> None:
        """FR-041: Immediately suspend autonomous control and hand back to operator."""
        self._clear_inspection()
        self._takeoff_wait_until = None
        self._takeoff_wait_pending = False
        self.mode = AutopilotMode.MANUAL_OVERRIDE
        self.active_path = []
        self.active_goal = None
        self._pending_commands.append("hover")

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
            self._clear_inspection()
            self.mode = AutopilotMode.LOST_LOCALIZATION
            self.active_path = []
            return ControlCommand.hover()

        if self.mode == AutopilotMode.INSPECTING:
            return self._step_inspect(now_sec)
        if self.mode == AutopilotMode.EXPLORING:
            if self._takeoff_wait_pending:
                self._takeoff_wait_until = now_sec + self.config.takeoff_wait_sec
                self._takeoff_wait_pending = False
            if self._takeoff_wait_until is not None:
                if now_sec < self._takeoff_wait_until:
                    return ControlCommand.hover()
                self._takeoff_wait_until = None
            return self._step_explore()
        if self.mode == AutopilotMode.RTH:
            return self._step_rth()

        return ControlCommand.hover()

    def _step_inspect(self, now_sec: float) -> ControlCommand:
        if (
            self._active_inspection is None
            or self._inspection_deadline is None
            or self._collision_warning
            or now_sec >= self._inspection_deadline
        ):
            self._clear_inspection(ended_at_sec=now_sec)
            self.mode = AutopilotMode.EXPLORING
            return ControlCommand.hover()

        action = self._active_inspection.action
        if action == "STEP_BACK_AND_TILT":
            return ControlCommand(
                vx=-self.config.inspection_step_back_speed,
                vy=0.0,
                vz=0.10,
                wz=0.0,
            )
        if action == "ORBIT_ARC_30_DEG":
            return ControlCommand(
                vx=0.0,
                vy=self.config.inspection_orbit_speed,
                vz=0.0,
                wz=-self.config.inspection_yaw_rate,
            )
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

    def _complete_rth_landing(self) -> ControlCommand:
        self.mode = AutopilotMode.LANDED_HOME
        self.active_path = []
        self.active_goal = None
        if self.config.auto_land_on_rth:
            self._pending_commands.append("land")
            self.is_airborne = False
        return ControlCommand.hover()

    def _step_rth(self) -> ControlCommand:
        assert self.current_pose is not None
        assert self.home_pose is not None

        if self.current_pose.position.distance_to(self.home_pose.position) <= self.config.home_tolerance_m:
            return self._complete_rth_landing()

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
            return self._complete_rth_landing()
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
