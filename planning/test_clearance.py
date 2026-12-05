import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from planning.clearance import (
    Boxes, VoxelSurface, box_distance, correction, fit, measure, sweep,
    X500_RADII,
)


class ClearanceTest(unittest.TestCase):
    def test_airframe_yaw_changes_clearance(self):
        wall = Boxes([[0, 0.60, 0]], [[3.0, 0.10, 1.0]])
        p = [[0, 0, 0], [1, 0, 0]]
        axis_aligned, pad = sweep(p, Rotation.from_euler("z", [0, 0]).as_quat())
        diagonal, pad_diagonal = sweep(p, Rotation.from_euler("z", [45, 45], degrees=True).as_quat())
        self.assertAlmostEqual(measure(wall, axis_aligned, pad).upper, 0.178)
        self.assertLess(measure(wall, diagonal, pad_diagonal).upper, 0.108)

    def test_angular_sweep_detects_intermediate_rotor_contact(self):
        wall = Boxes([[0, 0.48, 0]], [[2.0, 0.1, 1.0]])
        p = [[0, 0, 0], [0, 0, 0]]
        points, pad = sweep(p, Rotation.from_euler("z", [0, 90], degrees=True).as_quat())
        self.assertTrue((box_distance(points[[0, -1]], wall.centers[0], wall.half_extents[0])
                         - X500_RADII > 0).all())
        self.assertLess(measure(wall, points, pad).upper, 0)

    def test_voxel_distance_matches_brute_force_including_penetration(self):
        rng = np.random.default_rng(519)
        centers = rng.integers(-8, 9, (400, 3)) * 0.15
        x = rng.uniform(-1.3, 1.3, (37, 3))
        x = np.vstack([x, centers[:10]])
        exact = Boxes(centers, np.full_like(centers, 0.075))
        np.testing.assert_allclose(VoxelSurface(centers, 0.15).query(x), exact.query(x))

    def test_surface_age_uses_nearby_voxel_hit_time(self):
        centers = [[0, 0, 0], [2, 0, 0]]
        frame = VoxelSurface(centers, 0.15, hit_stamps=[1_000_000_000, 1_800_000_000],
                             current_stamp=2_000_000_000)
        self.assertEqual(frame.features([0.2, 0, 0]), (1, 1.0))
        self.assertEqual(frame.features([1.8, 0, 0]), (1, 0.2))

    def test_small_group_falls_back_to_pooled_margin(self):
        rows = [(15, 0.1, 0.19, 0.18)] * 40 + [(2, 0.9, 0.25, 0.13)] * 10
        model = fit(rows)
        self.assertAlmostEqual(correction(model, 15, 0.1), 0.01)
        self.assertAlmostEqual(correction(model, 2, 0.9), 0.12)


if __name__ == "__main__":
    unittest.main()
