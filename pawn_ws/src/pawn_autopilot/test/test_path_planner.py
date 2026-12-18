import unittest

from pawn_autopilot.models import HazardZone, Vec3
from pawn_autopilot.path_planner import PlannerConfig, VoxelPathPlanner


class TestVoxelPathPlanner(unittest.TestCase):
    def test_plans_around_wall(self):
        planner = VoxelPathPlanner(PlannerConfig(resolution_m=0.25, robot_radius_m=0.25))
        # Vertical wall at x = 2.0, spanning y in [-1.0, 1.0], z in [0.4, 2.4]
        wall = [
            Vec3(2.0, y * 0.2, z * 0.2)
            for y in range(-5, 6)
            for z in range(2, 13)
        ]
        planner.update_obstacles(wall)

        start = Vec3(0.5, 0.0, 1.2)
        goal = Vec3(3.5, 0.0, 1.2)
        path = planner.plan(start, goal)
        self.assertIsNotNone(path)
        assert path is not None
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        # Path must route around the wall in Y (not straight through x=2, y=0)
        self.assertTrue(any(abs(wp.y) > 0.9 for wp in path))
        for wp in path[1:-1]:
            self.assertFalse(planner.is_point_blocked(wp))

    def test_avoids_hazard_exclusion_zone(self):
        planner = VoxelPathPlanner(PlannerConfig(resolution_m=0.25, robot_radius_m=0.25))
        hazard = HazardZone(
            hazard_id=7,
            hazard_type="FIRE",
            position=Vec3(2.0, 0.0, 1.2),
            radius=0.8,
        )
        planner.update_hazards([hazard])

        path = planner.plan(Vec3(0.0, 0.0, 1.2), Vec3(4.0, 0.0, 1.2))
        self.assertIsNotNone(path)
        assert path is not None
        for wp in path:
            self.assertGreater(wp.distance_to(hazard.position), hazard.radius)

    def test_returns_none_if_goal_inside_obstacle(self):
        planner = VoxelPathPlanner(PlannerConfig(resolution_m=0.25, robot_radius_m=0.25))
        planner.update_obstacles([Vec3(2.0, 0.0, 1.2)])
        self.assertIsNone(planner.plan(Vec3(0.0, 0.0, 1.2), Vec3(2.0, 0.0, 1.2)))


if __name__ == "__main__":
    unittest.main()
