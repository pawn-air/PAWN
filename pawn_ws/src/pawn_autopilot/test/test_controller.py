import math
import unittest

from pawn_autopilot.controller import (
    AutopilotConfig,
    AutopilotController,
    parse_active_inspection_goals_json,
)
from pawn_autopilot.models import (
    ActiveInspectionGoal,
    AutopilotMode,
    Frontier,
    HazardZone,
    Pose3D,
    Vec3,
    wrap_angle,
)


class TestAutopilotController(unittest.TestCase):
    def _integrate_pose(self, pose: Pose3D, vx: float, vy: float, vz: float, wz: float, dt: float) -> Pose3D:
        cy = math.cos(pose.yaw)
        sy = math.sin(pose.yaw)
        vx_w = cy * vx - sy * vy
        vy_w = sy * vx + cy * vy
        new_pos = Vec3(
            pose.position.x + vx_w * dt,
            pose.position.y + vy_w * dt,
            pose.position.z + vz * dt,
        )
        return Pose3D(position=new_pos, yaw=wrap_angle(pose.yaw + wz * dt))

    def test_closed_loop_explore_then_rth(self):
        ctrl = AutopilotController(
            config=AutopilotConfig(max_no_frontier_cycles=2, home_tolerance_m=0.35)
        )
        pose = Pose3D(position=Vec3(0.0, 0.0, 1.2), yaw=0.0)
        t = 0.0
        dt = 0.1

        ctrl.update_pose(pose, t)
        ctrl.update_frontiers([Frontier(Vec3(2.5, 0.5, 1.2))])
        # Place a fire hazard between home and frontier to verify hazard avoidance
        hazard = HazardZone(hazard_id=1, hazard_type="FIRE", position=Vec3(1.2, 0.2, 1.2), radius=0.5)
        ctrl.update_hazards([hazard])

        self.assertTrue(ctrl.start_exploration())
        self.assertEqual(ctrl.mode, AutopilotMode.EXPLORING)

        reached_rth = False
        for _ in range(400):
            t += dt
            ctrl.update_pose(pose, t)
            cmd = ctrl.step(t)
            pose = self._integrate_pose(pose, cmd.vx, cmd.vy, cmd.vz, cmd.wz, dt)
            # Never enter the fire hazard core
            self.assertGreater(pose.position.distance_to(hazard.position), hazard.radius * 0.85)
            if ctrl.mode == AutopilotMode.RTH:
                reached_rth = True
            if ctrl.mode == AutopilotMode.LANDED_HOME:
                break

        self.assertTrue(reached_rth)
        self.assertEqual(ctrl.mode, AutopilotMode.LANDED_HOME)
        self.assertLessEqual(pose.position.distance_to(Vec3(0.0, 0.0, 1.2)), 0.4)

    def test_low_battery_triggers_rth(self):
        ctrl = AutopilotController(config=AutopilotConfig(low_battery_rth_pct=20.0))
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.start_exploration()
        ctrl.update_pose(Pose3D(Vec3(3.0, 0.0, 1.0)), 1.0)
        ctrl.update_battery(18.0)
        self.assertEqual(ctrl.mode, AutopilotMode.RTH)

    def test_localization_loss_hovers(self):
        ctrl = AutopilotController(config=AutopilotConfig(pose_timeout_sec=1.0))
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.update_frontiers([Frontier(Vec3(2.0, 0.0, 1.0))])
        ctrl.start_exploration()

        # Pose becomes stale after 2.0s
        cmd = ctrl.step(2.0)
        self.assertEqual(ctrl.mode, AutopilotMode.LOST_LOCALIZATION)
        self.assertEqual((cmd.vx, cmd.vy, cmd.vz, cmd.wz), (0.0, 0.0, 0.0, 0.0))

    def test_manual_override_suspends_autonomy(self):
        ctrl = AutopilotController()
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.update_frontiers([Frontier(Vec3(2.0, 0.0, 1.0))])
        ctrl.start_exploration()

        ctrl.manual_override()
        cmd = ctrl.step(0.2)
        self.assertEqual(ctrl.mode, AutopilotMode.MANUAL_OVERRIDE)
        self.assertEqual((cmd.vx, cmd.vy, cmd.vz, cmd.wz), (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(ctrl.pop_pending_commands(), ["hover"])

    def test_parse_active_inspection_goals_json(self):
        wrapped = parse_active_inspection_goals_json(
            '{"goals": [{"action": "STEP_BACK_AND_TILT", "track_id": 7, "reason": "low_conf", "priority": "high", "duration_sec": 1.5}]}'
        )
        self.assertEqual(
            wrapped,
            [
                ActiveInspectionGoal(
                    action="STEP_BACK_AND_TILT",
                    track_id=7,
                    reason="low_conf",
                    priority="HIGH",
                    duration_sec=1.5,
                )
            ],
        )

        as_list = parse_active_inspection_goals_json(
            '[{"action": "ORBIT_ARC_30_DEG", "track_id": 3}, {"bad": "no_action"}]'
        )
        self.assertEqual(len(as_list), 1)
        self.assertEqual(as_list[0].action, "ORBIT_ARC_30_DEG")
        self.assertEqual(as_list[0].track_id, 3)
        self.assertEqual(as_list[0].priority, "MEDIUM")
        self.assertEqual(as_list[0].duration_sec, 2.0)

        single_dict = parse_active_inspection_goals_json(
            '{"action": "STEP_BACK_AND_TILT", "priority": "CRITICAL"}'
        )
        self.assertEqual(len(single_dict), 1)
        self.assertEqual(single_dict[0].action, "STEP_BACK_AND_TILT")
        self.assertEqual(single_dict[0].priority, "CRITICAL")

        tracker_payload = parse_active_inspection_goals_json(
            '{"goals": [{"action": "ORBIT_ARC_30_DEG", "target_track_id": 42, "reason": "partial_view", "priority": "HIGH"}]}'
        )
        self.assertEqual(
            tracker_payload,
            [
                ActiveInspectionGoal(
                    action="ORBIT_ARC_30_DEG",
                    track_id=42,
                    reason="partial_view",
                    priority="HIGH",
                    duration_sec=2.0,
                )
            ],
        )

        for malformed in ("", "   ", "{not json", "123", '{"goals": "not_a_list"}', "{}"):
            self.assertEqual(parse_active_inspection_goals_json(malformed), [])

    def test_active_inspection_step_back_and_orbit_with_cooldown(self):
        cfg = AutopilotConfig(
            inspection_step_back_speed=0.25,
            inspection_orbit_speed=0.25,
            inspection_yaw_rate=0.35,
            inspection_duration_sec=2.0,
            inspection_cooldown_sec=8.0,
            pose_timeout_sec=10.0,
        )
        ctrl = AutopilotController(config=cfg)
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.update_frontiers([Frontier(Vec3(3.0, 0.0, 1.0))])
        ctrl.start_exploration(0.0)

        goals = [
            ActiveInspectionGoal(action="ORBIT_ARC_30_DEG", track_id=1, priority="LOW", duration_sec=2.0),
            ActiveInspectionGoal(action="STEP_BACK_AND_TILT", track_id=2, priority="CRITICAL", duration_sec=1.5),
        ]
        self.assertTrue(ctrl.update_active_inspection_goals(goals, 1.0))
        self.assertEqual(ctrl.mode, AutopilotMode.INSPECTING)

        cmd = ctrl.step(1.5)
        self.assertAlmostEqual(cmd.vx, -0.25)
        self.assertAlmostEqual(cmd.vy, 0.0)
        self.assertAlmostEqual(cmd.vz, 0.10)
        self.assertAlmostEqual(cmd.wz, 0.0)

        # Deadline passed at 2.5s -> returns to EXPLORING with hover and starts cooldown
        cmd_done = ctrl.step(2.5)
        self.assertEqual(ctrl.mode, AutopilotMode.EXPLORING)
        self.assertEqual((cmd_done.vx, cmd_done.vy, cmd_done.vz, cmd_done.wz), (0.0, 0.0, 0.0, 0.0))

        # Rejected during 8.0s cooldown (at t=6.0s)
        orbit_goal = [ActiveInspectionGoal(action="ORBIT_ARC_30_DEG", track_id=3, priority="HIGH", duration_sec=0.0)]
        self.assertFalse(ctrl.update_active_inspection_goals(orbit_goal, 6.0))
        self.assertEqual(ctrl.mode, AutopilotMode.EXPLORING)

        # Accepted after cooldown (at t=10.5s); duration_sec=0.0 falls back to config (2.0s)
        ctrl.update_pose(Pose3D(Vec3(0.5, 0.0, 1.0)), 10.5)
        self.assertTrue(ctrl.update_active_inspection_goals(orbit_goal, 10.5))
        self.assertEqual(ctrl.mode, AutopilotMode.INSPECTING)

        cmd_orbit = ctrl.step(11.0)
        self.assertAlmostEqual(cmd_orbit.vx, 0.0)
        self.assertAlmostEqual(cmd_orbit.vy, 0.25)
        self.assertAlmostEqual(cmd_orbit.vz, 0.0)
        self.assertAlmostEqual(cmd_orbit.wz, -0.35)

        cmd_orbit_done = ctrl.step(12.5)
        self.assertEqual(ctrl.mode, AutopilotMode.EXPLORING)
        self.assertEqual((cmd_orbit_done.vx, cmd_orbit_done.vy, cmd_orbit_done.vz, cmd_orbit_done.wz), (0.0, 0.0, 0.0, 0.0))

    def test_inspection_preemption_by_collision_battery_and_override(self):
        # 1) Collision warning preemption
        ctrl = AutopilotController(config=AutopilotConfig(pose_timeout_sec=10.0))
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.start_exploration(0.0)
        goal = [ActiveInspectionGoal(action="STEP_BACK_AND_TILT", priority="HIGH", duration_sec=3.0)]
        self.assertTrue(ctrl.update_active_inspection_goals(goal, 1.0))
        ctrl.update_closest_obstacle(Vec3(0.3, 0.0, 0.0), collision_warning=True)
        cmd = ctrl.step(1.2)
        self.assertEqual(ctrl.mode, AutopilotMode.EXPLORING)
        self.assertEqual((cmd.vx, cmd.vy, cmd.vz, cmd.wz), (0.0, 0.0, 0.0, 0.0))

        # 2) Low battery preemption -> RTH
        ctrl2 = AutopilotController(config=AutopilotConfig(low_battery_rth_pct=20.0, pose_timeout_sec=10.0))
        ctrl2.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl2.start_exploration(0.0)
        ctrl2.update_pose(Pose3D(Vec3(2.0, 0.0, 1.0)), 0.5)
        self.assertTrue(ctrl2.update_active_inspection_goals(goal, 1.0))
        self.assertEqual(ctrl2.mode, AutopilotMode.INSPECTING)
        ctrl2.update_battery(15.0)
        self.assertEqual(ctrl2.mode, AutopilotMode.RTH)

        # 3) Manual override preemption -> MANUAL_OVERRIDE + "hover" command
        ctrl3 = AutopilotController(config=AutopilotConfig(pose_timeout_sec=10.0))
        ctrl3.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl3.start_exploration(0.0)
        self.assertTrue(ctrl3.update_active_inspection_goals(goal, 1.0))
        self.assertEqual(ctrl3.mode, AutopilotMode.INSPECTING)
        ctrl3.manual_override()
        self.assertEqual(ctrl3.mode, AutopilotMode.MANUAL_OVERRIDE)
        self.assertEqual(ctrl3.pop_pending_commands(), ["hover"])
        cmd3 = ctrl3.step(1.2)
        self.assertEqual((cmd3.vx, cmd3.vy, cmd3.vz, cmd3.wz), (0.0, 0.0, 0.0, 0.0))

    def test_discrete_command_lifecycle_takeoff_and_land(self):
        cfg = AutopilotConfig(
            auto_takeoff_on_explore=True,
            auto_land_on_rth=True,
            takeoff_wait_sec=2.5,
            pose_timeout_sec=10.0,
            home_tolerance_m=0.35,
        )
        ctrl = AutopilotController(config=cfg)
        ctrl.update_pose(Pose3D(Vec3(0.0, 0.0, 1.0)), 0.0)
        ctrl.update_frontiers([Frontier(Vec3(3.0, 0.0, 1.0))])

        # Start exploration without now_sec -> latches takeoff_wait on first step()
        self.assertTrue(ctrl.start_exploration())
        self.assertTrue(ctrl.is_airborne)
        self.assertEqual(ctrl.pop_pending_commands(), ["takeoff"])
        self.assertEqual(ctrl.pop_pending_commands(), [])

        # First step at t=1.0 latches wait until 3.5s -> hovers
        cmd_wait_1 = ctrl.step(1.0)
        self.assertEqual((cmd_wait_1.vx, cmd_wait_1.vy, cmd_wait_1.vz, cmd_wait_1.wz), (0.0, 0.0, 0.0, 0.0))
        cmd_wait_2 = ctrl.step(3.4)
        self.assertEqual((cmd_wait_2.vx, cmd_wait_2.vy, cmd_wait_2.vz, cmd_wait_2.wz), (0.0, 0.0, 0.0, 0.0))

        # At t=3.5 wait expires -> moves toward frontier
        cmd_move = ctrl.step(3.5)
        self.assertGreater(cmd_move.vx, 0.0)

        # Trigger RTH near home -> transitions to LANDED_HOME, queues "land", sets is_airborne=False
        ctrl.update_pose(Pose3D(Vec3(0.1, 0.0, 1.0)), 4.0)
        self.assertTrue(ctrl.trigger_rth())
        cmd_land = ctrl.step(4.1)
        self.assertEqual(ctrl.mode, AutopilotMode.LANDED_HOME)
        self.assertFalse(ctrl.is_airborne)
        self.assertEqual((cmd_land.vx, cmd_land.vy, cmd_land.vz, cmd_land.wz), (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(ctrl.pop_pending_commands(), ["land"])

        # Re-starting exploration while already airborne does not emit another takeoff
        ctrl.set_airborne(True)
        self.assertTrue(ctrl.start_exploration(5.0))
        self.assertEqual(ctrl.pop_pending_commands(), [])


if __name__ == "__main__":
    unittest.main()
