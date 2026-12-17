import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import Edge, optimize, relative, wrap
from slam.native_graph import solve, apply_se3


class NativeGraph(unittest.TestCase):
    def setUp(self):
        self.raw = np.array([[0., 1., 0., 3.1], [1., 1., .2, -3.12], [2., 1., 0., -3.]])
        self.edges = [Edge(i, i+1, relative(a, b), np.full(4, .08))
                      for i, (a, b) in enumerate(zip(self.raw, self.raw[1:]))]
        self.loop = Edge(0, 2, relative(self.raw[0], self.raw[2]) + [.15, 0, 0, 0],
                         np.full(4, .04), True)

    def test_wrap_and_closure(self):
        edges = self.edges + [self.loop]
        baseline = optimize(self.raw, edges)
        for method in ("isam2", "batch"):
            result, timing = solve(self.raw, edges, method=method, repeats=2)
            self.assertEqual(timing.shape, (2, 3))
            np.testing.assert_allclose(result, baseline, atol=2e-4)
            np.testing.assert_allclose(result[0], self.raw[0], atol=1e-8)

    def test_tilted_chain_and_extrapolation(self):
        attitudes = Rotation.from_euler("ZYX", np.c_[self.raw[:, 3], [.1, .2, .3], [0., -.05, .1]])
        stamps = np.arange(3.)
        estimate = np.c_[stamps, self.raw[:, :3], attitudes.as_quat()]
        estimate[:, 0] = [-1, .5, 4]
        for method in ("isam2", "batch"):
            result, _ = solve(self.raw, self.edges, attitudes=attitudes, method=method)
            corrected = apply_se3(estimate, stamps, self.raw, attitudes, result)
            np.testing.assert_allclose(corrected[:, :4], estimate[:, :4], atol=1e-9)
            delta = Rotation.from_quat(corrected[:, 4:]) * attitudes.inv()
            np.testing.assert_allclose(delta.magnitude(), 0, atol=1e-9)

    def test_robust_loop(self):
        outlier = Edge(0, 2, self.loop.transform + [4, 0, 0, 0], self.loop.sigma, True)
        errors = []
        for kernel in ("cauchy", "huber", "gaussian"):
            result, _ = solve(self.raw, self.edges + [outlier], kernel=kernel)
            errors.append(np.linalg.norm(result[-1, :3] - self.raw[-1, :3]))
        self.assertLess(errors[0], errors[1])
        self.assertLess(errors[1], errors[2])

    def test_invalid_graph(self):
        for edges in (self.edges[:1], self.edges + [self.edges[0]],
                      self.edges + [Edge(0, 2, np.zeros(4), np.zeros(4), True)]):
            with self.assertRaises(ValueError):
                solve(self.raw, edges)

    def test_frozen_recordings(self):
        import csv
        import json
        from pathlib import Path

        for name in ("eee_02", "eee_03"):
            path = Path("results/slam/solver") / name
            data = json.loads(path.with_suffix(".json").read_text())
            raw = np.asarray(data["odom"])
            edges = [Edge(e["start"], e["end"], np.array(e["transform"]), np.array(e["sigma"]), e["loop"])
                     for e in data["edges"]]
            with path.with_suffix(".csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 119)
            self.assertEqual(len({(r["drift"], r["method"], r["mode"], r["kernel"], r["loop_sigma"])
                                  for r in rows}), len(rows))
            self.assertEqual({int(r["frames"]) for r in rows}, {len(raw)})
            self.assertEqual({int(r["loops"]) for r in rows if r["method"] != "raw"},
                             {sum(edge.loop for edge in edges)})
            self.assertEqual(len({r["matches"] for r in rows}), 1)
            self.assertEqual(len([r for r in rows if r["trials"] == "100"]), 4)
            # SciPy stops at a different point on weakly constrained trajectories.
            # Evaluate all three solutions with the same independent block cost.
            def cost(poses):
                total = 0
                for edge in edges:
                    error = relative(poses[edge.start], poses[edge.end]) - edge.transform
                    error[3] = wrap(error[3])
                    squared = np.sum((error / edge.sigma)**2)
                    total += 16*np.log1p(squared/16) if edge.loop else squared
                return total

            reference = optimize(raw, edges)
            batch, _ = solve(raw, edges)
            incremental, _ = solve(raw, edges, method="isam2")
            np.testing.assert_allclose(batch, incremental, atol=1e-4, rtol=0)
            for result in (batch, incremental):
                np.testing.assert_allclose(result[0], raw[0], atol=1e-7)
                self.assertLess(cost(result), cost(raw))
                self.assertLessEqual(cost(result), cost(reference) * 1.001)
                # One tenth of a map voxel, with a separate angular bound.
                xyz = np.linalg.norm(result[:, :3] - reference[:, :3], axis=1)
                self.assertLess(xyz.max(), .015)
                self.assertLess(abs(wrap(result[:, 3] - reference[:, 3])).max(), .001)
