import unittest

import numpy as np

from planning.voxel import Occupancy, plan


class VoxelPlannerTest(unittest.TestCase):
    def test_lidar_ray_marks_free_unknown_and_occupied(self):
        grid = Occupancy([0, 0, 0], (12, 5, 5), 0.20)
        grid.integrate([0.1, 0.5, 0.5], [[1.5, 0.5, 0.5]])
        field = grid.snapshot()
        self.assertTrue(field.free[3, 2, 2])
        self.assertTrue(field.occupied[7, 2, 2])
        self.assertFalse(field.free[8, 2, 2])
        self.assertAlmostEqual(field.esdf[5, 2, 2], 0.4)
        self.assertLess(field.esdf[7, 2, 2], 0)

    def test_shortcut_and_a_star_respect_obstacle(self):
        grid = Occupancy([0, 0, 0], (26, 26, 12), 0.20)
        grid.evidence.fill(-3)
        grid.evidence[10:15, 7:19, :] = 8
        field = grid.snapshot()
        start, goal = grid.centers([4, 13, 6]), grid.centers([21, 13, 6])
        radius = 0.33
        self.assertFalse(field.segment_is_clear(start, goal, radius))
        result = plan(field, start, goal, radius)
        self.assertTrue(result.reaches_goal)
        self.assertGreater(result.expanded, 0)
        self.assertTrue(all(field.segment_is_clear(a, b, radius)
                            for a, b in zip(result.path, result.path[1:])))
        self.assertTrue(field.segment_is_clear(start, result.target, radius))

    def test_a_star_can_change_altitude(self):
        grid = Occupancy([0, 0, 0], (21, 9, 16), 0.20)
        grid.evidence.fill(-3)
        grid.evidence[9:12, :, :8] = 8
        field = grid.snapshot()
        start, goal = grid.centers([4, 4, 6]), grid.centers([16, 4, 6])
        result = plan(field, start, goal, 0.31, height_limits=(1.2, 2.5))
        self.assertTrue(result.reaches_goal)
        self.assertGreater(max(point[2] for point in result.path), 1.91)

    def test_unknown_gap_is_not_a_shortcut(self):
        grid = Occupancy([0, 0, 0], (21, 11, 12), 0.20)
        grid.evidence[:9] = -3
        grid.evidence[11:] = -3
        field = grid.snapshot()
        start, goal = grid.centers([4, 5, 6]), grid.centers([17, 5, 6])
        result = plan(field, start, goal, 0.3)
        self.assertIsNotNone(result)
        self.assertFalse(result.reaches_goal)
        self.assertLess(result.target[0], 1.8)

    def test_fixed_margin_changes_clearance_decision(self):
        grid = Occupancy([0, 0, 0], (20, 15, 12), 0.10)
        grid.evidence.fill(-3)
        grid.evidence[:, [1, 13], :] = 8
        field = grid.snapshot()
        start, finish = grid.centers([6, 7, 6]), grid.centers([13, 7, 6])
        self.assertTrue(field.segment_is_clear(start, finish, 0.47))
        self.assertFalse(field.segment_is_clear(start, finish, 0.57))


if __name__ == "__main__":
    unittest.main()
