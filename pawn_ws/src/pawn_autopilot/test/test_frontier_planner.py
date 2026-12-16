import math
import unittest

from pawn_autopilot.frontier_planner import FrontierPlanner
from pawn_autopilot.models import Frontier, HazardZone, Pose3D, Vec3


class TestFrontierPlanner(unittest.TestCase):
    def test_prefers_closer_aligned_frontier(self):
        planner = FrontierPlanner()
        pose = Pose3D(position=Vec3(0.0, 0.0, 1.0), yaw=0.0)
        frontiers = [
            Frontier(Vec3(-2.0, 0.0, 1.0)),  # behind drone
            Frontier(Vec3(2.0, 0.0, 1.0)),   # straight ahead
            Frontier(Vec3(5.0, 0.0, 1.0)),   # farther ahead
        ]
        chosen = planner.select_best(pose, frontiers)
        self.assertIsNotNull(chosen)
        self.assertEqual(chosen.position, Vec3(2.0, 0.0, 1.0))

    def test_excludes_hazard_and_visited_frontiers(self):
        planner = FrontierPlanner()
        pose = Pose3D(position=Vec3(0.0, 0.0, 1.0), yaw=0.0)
        f_hazard = Frontier(Vec3(1.5, 0.0, 1.0))
        f_visited = Frontier(Vec3(2.0, 0.5, 1.0))
        f_safe = Frontier(Vec3(2.5, -1.0, 1.0))

        hazards = [HazardZone(hazard_id=1, hazard_type="FIRE", position=Vec3(1.5, 0.1, 1.0), radius=1.0)]
        planner.mark_visited(Vec3(2.0, 0.5, 1.0))

        chosen = planner.select_best(pose, [f_hazard, f_visited, f_safe], hazards=hazards)
        self.assertIsNotNull(chosen)
        self.assertEqual(chosen.position, f_safe.position)

    def test_filters_altitude_bounds(self):
        planner = FrontierPlanner()
        pose = Pose3D(position=Vec3(0.0, 0.0, 1.0), yaw=0.0)
        frontiers = [
            Frontier(Vec3(2.0, 0.0, 0.1)),  # too low
            Frontier(Vec3(2.0, 0.0, 4.0)),  # too high
        ]
        self.assertIsNone(planner.select_best(pose, frontiers))

    def assertIsNotNull(self, value):
        self.assertIsNotNone(value)


if __name__ == "__main__":
    unittest.main()
