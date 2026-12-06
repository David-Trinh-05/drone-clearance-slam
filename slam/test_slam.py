import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from slam.backend import PoseGraph
from slam.graph import Edge, compose, correction, optimize, relative, rotate, wrap
from slam.registration import Scan, register, scan_points


def room():
    rng = np.random.default_rng(18)
    result = []
    for x in (-3.0, 9.0):
        result.append(np.column_stack((np.full(1400, x), rng.uniform(-3, 5, 1400),
                                       rng.uniform(-0.95, 1.15, 1400))))
    for y in (-3.0, 5.0):
        result.append(np.column_stack((rng.uniform(-3, 9, 1500), np.full(1500, y),
                                       rng.uniform(-0.95, 1.15, 1500))))
    for x, y in ((1.5, 1.2), (3.8, -1.3), (6.7, 2.2)):
        result.append(np.column_stack((rng.uniform(x, x+0.55, 800),
                                       np.full(800, y), rng.uniform(-0.9, 0.9, 800))))
    result.append(np.column_stack((rng.uniform(-3, 9, 1500), rng.uniform(-3, 5, 1500),
                                   np.full(1500, -0.94))))
    return np.concatenate(result)


class SlamTest(unittest.TestCase):
    def test_map_correction_leaves_local_pose_unchanged(self):
        raw = np.array([7.0, 2.0, 1.5, 1.1])
        corrected = np.array([6.6, 1.75, 1.45, 1.24])
        frame = correction(raw, corrected)
        np.testing.assert_allclose(compose(frame, raw), corrected)
        np.testing.assert_array_equal(raw, [7, 2, 1.5, 1.1])
        np.testing.assert_allclose(relative(compose(frame, raw), compose(frame, raw + [0.1,0,0,0])),
                                   relative(raw, raw + [0.1,0,0,0]), atol=1e-12)

    def test_icp_corrects_translation_height_and_yaw(self):
        reference = Scan(scan_points(room()))
        motion = np.array([0.31, -0.10, 0.07, 0.14])
        query = Scan(scan_points(rotate(room() - motion[:3], -motion[3])))
        outcome = register(reference, query, motion + [0.12, -0.16, 0.06, 0.08])
        self.assertEqual(outcome.reason, "verified")
        np.testing.assert_allclose(outcome.pose, motion, atol=0.035)

    def test_parallel_aisle_is_rejected_even_with_high_overlap(self):
        x, z = np.meshgrid(np.arange(-4.0, 4.01, 0.11), np.arange(-0.9, 1.1, 0.10))
        cloud = np.concatenate([np.column_stack((x.ravel(), np.full(x.size, y), z.ravel()))
                                for y in (-0.7, 0.7)])
        old = Scan(scan_points(cloud))
        candidate = Scan(scan_points(cloud))
        result = register(old, candidate, np.zeros(4))
        self.assertGreater(result.overlap, 0.95)
        self.assertEqual(result.reason, "degenerate_geometry")

    def test_pose_graph_reduces_closed_trajectory_drift(self):
        points = np.array([[0, 0], [2, 0], [4, 0], [4, 2], [2, 2], [0, 2], [0, 0.]])
        true = np.column_stack((points, np.full(len(points), 1.5), np.zeros(len(points))))
        raw = true + np.linspace(0, 1, len(points))[:, None] * [0.36, -0.23, 0.10, 0.11]
        edges = [Edge(i-1, i, relative(raw[i-1], raw[i]), np.full(4, .07)) for i in range(1,len(raw))]
        edges.append(Edge(0, len(raw)-1, np.zeros(4), np.full(4, .04), loop=True))
        edges.append(Edge(1, len(raw)-2, relative(true[1], true[-2]), np.full(4, .06), loop=True))
        result = optimize(raw, edges)
        self.assertLess(np.linalg.norm(result[-1,:3]-true[-1,:3]), 0.03)
        np.testing.assert_allclose(result[0], true[0])
        self.assertLess(abs(wrap(result[-1,3])), 0.02)

    def test_full_backend_requires_revisiting_confirmed_scans(self):
        graph = PoseGraph()
        surface = room()
        path = np.r_[np.linspace(0, 5.4, 11), np.linspace(5.1, 0, 11)]
        for i, x in enumerate(path):
            p = np.array([x, 0., 1.5])
            heading = 0.5
            body = rotate(surface - [x,0,0], -heading)
            drift = (i / (len(path)-1)) * np.array([0.16, 0.22, 0.06])
            graph.ingest(i * 1_800_000_000, body, p + drift,
                         Rotation.from_euler("z", heading).as_quat(), [0, 0, 0])
        self.assertGreater(graph.revision, 0, graph.events)
        self.assertTrue(any(e["result"] == "awaiting_confirmation" for e in graph.events))
        self.assertLess(np.linalg.norm(graph.poses[-1][:3] - [0,0,1.5]), 0.14)


if __name__ == "__main__":
    unittest.main()
