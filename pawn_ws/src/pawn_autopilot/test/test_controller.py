import math
import unittest

from pawn_autopilot.controller import AutopilotConfig, AutopilotController
from pawn_autopilot.models import AutopilotMode, Frontier, HazardZone, Pose3D, Vec3, wrap_angle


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


if __name__ == "__main__":
    unittest.main()
