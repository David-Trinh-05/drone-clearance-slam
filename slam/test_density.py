"""Test information scaling, time neighbourhoods and the two-flight archive."""

import json
import unittest

import numpy as np

from slam.cross_data import FLIGHTS
from slam.cross_study import position_errors
from slam.density_study import ARCHIVE, DESKEW, SOURCES, audit, chain, load, summarize, trial
from slam.graph import Edge
from slam.loop_density import apply, moran, neighbours, policies, weights
from slam.native_graph import solve
from slam.robust_report import rows


class DensityTests(unittest.TestCase):
    def test_two_endpoint_boundary_and_no_transitive_merging(self):
        # Middle row touches both ends. Ends are too far apart to be neighbours.
        t = [[0, 20], [5, 25], [10, 30], [50, 51], [1, 51]]
        a = neighbours(t, 5)
        np.testing.assert_array_equal(a.sum(axis=1), [2, 3, 2, 1, 1])
        self.assertFalse(a[3, 4])
        self.assertFalse(a[0, 4])
        density, keep = weights(t, 5)
        np.testing.assert_allclose(density, [0.5, 1 / 3, 0.5, 1, 1])
        np.testing.assert_array_equal(keep, [1, 0, 1, 1, 1])
        order = [2, 1, 4, 3, 0]
        np.testing.assert_array_equal(weights(np.array(t)[order], 5)[1], keep[order])

    def test_reject_bad_input(self):
        for t in ([], [[3, 1]], [[2, 2]], [[1, np.nan]]):
            with self.assertRaises(ValueError):
                neighbours(t, 5)
        with self.assertRaises(ValueError):
            neighbours([[0, 20]], -1)
        with self.assertRaises(ValueError):
            moran([[0, 20], [1, 21]], [3, 3])
        with self.assertRaises(ValueError):
            moran([[0, 20], [10, 30]], [3, 4])

    def test_moran_sign_and_diagonal(self):
        t = np.array([[0, 20], [2, 21], [10, 40], [11, 43]])
        pos = moran(t, [-1, -1, 1, 1])
        self.assertEqual((pos["links"], pos["moran"]), (2, 1.0))
        self.assertEqual(moran(t, [1, -1, 1, -1])["moran"], -1.0)

    def test_information_not_standard_deviation(self):
        a = Edge(0, 1, np.zeros(4), np.ones(4))
        b = Edge(0, 2, np.ones(4), np.full(4, 0.1), True)
        out = apply([a, b, b], [0, 0.25])
        self.assertEqual(len(out), 2)
        self.assertIs(out[0], a)
        np.testing.assert_allclose(out[1].sigma, 0.2)
        np.testing.assert_allclose(b.sigma, 0.1)
        for bad in ([1, 1], [-1], [np.inf], [np.nan]):
            with self.assertRaises(ValueError):
                apply([a, b], bad)

    def test_duplicate_gaussian_measurements(self):
        raw = np.array([[0.0, 0, 0, 0], [1.0, 0, 0, 0], [2.0, 0, 0, 0]])
        edges = [Edge(i, i + 1, np.array([1.0, 0, 0, 0]), np.full(4, 0.1)) for i in (0, 1)]
        loop = Edge(0, 2, np.array([2.3, 0, 0, 0]), np.full(4, 0.1), True)

        def end(n, w):
            return solve(raw, apply(edges + [loop] * n, w), method="batch-qr", kernel="gaussian")[0][-1, 0]

        single = end(1, [1])
        self.assertAlmostEqual(single, 2.2, places=6)
        self.assertGreater(end(6, np.ones(6)), single)
        self.assertAlmostEqual(end(6, weights([[0, 20]] * 6, 5)[0]), single, places=6)


class DensityArchive(unittest.TestCase):
    def test_records_weights_and_replays(self):
        results = rows(ARCHIVE / "scores.csv")
        self.assertEqual(len(results), 600)
        previous = rows(DESKEW / "trajectories.csv")
        summary = rows(ARCHIVE / "comparison.csv")
        decision = json.loads((ARCHIVE / "decision.json").read_text())
        self.assertFalse(decision["consistent_density_gain"])
        for name in FLIGHTS:
            for source in SOURCES:
                track, data, ids = load(name, source)
                plan = list(policies(track["stamps"][ids]))
                self.assertEqual(len(plan), 75)
                for drift in (0, 1):
                    key = (name, source, str(drift))

                    def same(row, key=key):
                        return (row["name"], row["source"], row["drift"]) == key

                    subset = list(filter(same, results))
                    with np.load(ARCHIVE / f"{name}-{source}-{drift}.npz") as f:
                        np.testing.assert_array_equal(f["ids"], ids)
                        scales = f["weights"]
                        switches = f["switches"]
                    density, thin = weights(track["stamps"][ids], 5)
                    raw, edges = chain(data, drift)
                    for k, (r, (mode, w, seed, scale)) in enumerate(zip(subset, plan, strict=True)):
                        self.assertEqual((r["policy"], int(r["row"]), int(r["window_s"])), (mode, k, w))
                        self.assertEqual(r["seed"], "" if seed is None else str(seed))
                        np.testing.assert_allclose(scales[k], scale)
                        self.assertTrue(np.all(switches[k][scale == 0] == 0))
                        self.assertEqual(int(r["loops"]), np.count_nonzero(scale))
                        self.assertAlmostEqual(scale.sum(), float(r["nominal_sum"]))
                        self.assertAlmostEqual(scale @ (switches[k] ** 2), float(r["switched_sum"]))
                        if mode == "subset":
                            self.assertEqual(scale.sum(), thin.sum())
                        if mode == "shuffle":
                            np.testing.assert_allclose(np.sort(scale), np.sort(density))
                        if mode == "uniform" and w == 5:
                            self.assertAlmostEqual(scale.sum(), density.sum())
                        if mode in ("all", "odometry"):
                            target = (
                                "odometry"
                                if mode == "odometry"
                                else ("both" if source == "fixed" else "search")
                            )
                            base = next(
                                p
                                for p in previous
                                if p["name"] == name and p["mode"] == target and p["drift"] == str(drift)
                            )
                            self.assertAlmostEqual(float(r["rmse_m"]), float(base["rmse_m"]), places=6)
                        if source == "fixed" and not drift and seed is None and w in (0, 5):
                            poses, sw = trial(raw, edges, scale)
                            err = position_errors(name, poses, data, track)
                            self.assertAlmostEqual(np.sqrt(np.mean(err**2)), float(r["rmse_m"]), places=5)
                            np.testing.assert_allclose(sw, switches[k], atol=1e-5)
                    calculated = summarize(subset)
                    saved = next(filter(same, summary))
                    for field, value in calculated.items():
                        if isinstance(value, bool):
                            self.assertEqual(str(value), saved[field])
                            if source == "fixed" and not drift:
                                self.assertEqual(value, decision["flights"][name][field])
                        else:
                            self.assertAlmostEqual(value, float(saved[field]))
                if source == "fixed":
                    stored = next(x for x in rows(ARCHIVE / "correlation.csv") if x["name"] == name)
                    for field, v in audit(name, track, ids).items():
                        if field != "name":
                            self.assertAlmostEqual(v, float(stored[field]))
