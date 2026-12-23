"""Check planar degeneracy, full-information graph plumbing and recorded outcomes."""

import json
import unittest
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from slam.activation import stream
from slam.bounded_study import ARCHIVE as BOUNDED
from slam.cross_data import VIRAL
from slam.graph import Edge, rotate
from slam.native_graph import packed_information, solve
from slam.observability import FLOOR, SIGMA, curvature, jacobian, spectrum, vertical_support
from slam.observability_study import ARCHIVE, CASES, POLICIES, measurements, replay, runs, verdict
from slam.robust_report import rows


def proposals(vectors, stamps=None):
    n = 110
    times = np.arange(n, dtype=float) if stamps is None else stamps
    loops = [{"start": i, "end": j, "transform": z} for i, j, z in vectors]
    return list(stream(times, np.zeros((len(times), 4)), loops))


class GeometryTests(unittest.TestCase):
    def test_analytic_jacobian(self):
        rng = np.random.default_rng(42)
        points = rng.normal(size=(50, 3))
        normals = rng.normal(size=points.shape)
        z = np.array([0.3, -0.1, 2.0, 3.14])

        def f(p):
            return np.sum(normals * (rotate(points, p[3]) + p[:3]), axis=1)

        fd = np.column_stack([(f(z + d) - f(z - d)) / 2e-6 for d in np.eye(4) * 1e-6])
        np.testing.assert_allclose(jacobian(rotate(points, z[3]), normals), fd, atol=2e-9)

    def test_flat_floor_and_line(self):
        u, v = np.mgrid[-2:2:0.2, -2:2:0.2].reshape(2, -1)
        floor = np.c_[u, v, u * 0]
        h, n = curvature(floor, floor, np.zeros(4))
        self.assertEqual(n, len(floor))
        np.testing.assert_allclose(h, np.diag([0, 0, 1, 0]), atol=1e-10)
        values, _, w = spectrum(h)
        self.assertEqual(np.count_nonzero(values < 1e-8), 3)
        self.assertGreater(w[2, 2], 0.9)
        np.testing.assert_allclose(w.diagonal()[[0, 1, 3]], FLOOR)
        line = np.c_[u, u * 0, u * 0]
        for source, query in [(line, line), (floor, floor + 50), (floor, floor[:79])]:
            h, n = curvature(source, query, np.zeros(4))
            self.assertLess(n, 80)
            np.testing.assert_allclose(spectrum(h)[2], FLOOR * np.eye(4))

    def test_rotated_wall_weak_direction(self):
        a, b = np.mgrid[-2:2:0.2, -2:2:0.2].reshape(2, -1)
        wall = np.c_[a, -a, b]
        h, _ = curvature(wall, wall, np.zeros(4))
        _, _, w = spectrum(h)
        tangent = np.array([1, -1, 0, 0]) / np.sqrt(2)
        self.assertAlmostEqual(tangent @ w @ tangent, FLOOR)
        self.assertGreater(w[0, 1], 0.3)
        self.assertGreater(w[3, 3], 0.8)
        self.assertLessEqual(np.linalg.eigvalsh(w).max(), 1)

    def test_vertical_release_history(self):
        a = (0, 60, [0, 0, 0.15, 0])
        b = (12, 72, [0, 0, 0.23, 0])

        def check(other, gain=0.5, length=75):
            events = proposals([a, other], np.arange(length))
            return list(vertical_support(events, [gain * np.eye(4)] * len(events)))

        self.assertEqual(check(b), [-1, 60])
        self.assertEqual(check(b, length=74), [-1])
        self.assertEqual(check(b, gain=0.49), [-1, -1])
        for i, j, z in [
            (12, 73, 0.23),
            (13, 72, 0.23),
            (12, 72, 0.231),
            (12, 72, -0.15),
            (0, 72, 0.15),
            (12, 72, 0.149),
        ]:
            self.assertEqual(check((i, j, [0, 0, z, 0]), length=80), [-1, -1])

    def test_reject_invalid_inputs(self):
        for h in (np.eye(3), -np.eye(4), np.eye(4) * np.nan, np.triu(np.ones((4, 4)))):
            with self.assertRaises(ValueError):
                spectrum(h)
        with self.assertRaises(ValueError):
            curvature(np.zeros((90, 3)), np.zeros((90, 3)), [np.inf, 0, 0, 0])


class InformationTests(unittest.TestCase):
    def setUp(self):
        self.raw = np.zeros((2, 4))
        self.edges = [Edge(0, 1, np.zeros(4), SIGMA), Edge(0, 1, np.array([0.03, 0, 0, 0]), SIGMA, True)]
        self.w = np.eye(4)
        self.w[0, 2] = self.w[2, 0] = 0.65

    def test_native_cross_term_and_identity(self):
        def fit(w):
            return solve(self.raw, self.edges, kernel="switch", loop_weights=w, return_switches=True)

        plain = fit(None)
        same = fit([np.eye(4)])
        np.testing.assert_allclose(plain[0], same[0], atol=1e-10)
        np.testing.assert_allclose(plain[2], same[2], atol=1e-10)
        result, _, switch = fit([self.w])
        # Solve the two-position normal equations conditional on the fitted switch.
        w = self.w * switch[0] ** 2
        expected = SIGMA * np.linalg.solve(np.eye(4) + w, w @ (self.edges[-1].transform / SIGMA))
        self.assertGreater(result[1, 2], 0.002)
        np.testing.assert_allclose(result[1], expected, atol=1e-5)

    def test_information_and_trace_controls(self):
        r = np.zeros((4, 4))
        r[np.triu_indices(4)] = next(packed_information(self.edges, [self.w]))
        d = np.diag(1 / SIGMA)
        np.testing.assert_allclose(r.T @ r, d @ self.w @ d)
        settings = runs(np.array([-1]), np.array([60]), self.w[None])
        for key in ("diagonal", "scalar", "full"):
            self.assertAlmostEqual(np.trace(settings[key][1][0]), np.trace(self.w))
        for bad in ([], [-np.eye(4)], [np.ones((4, 4))], [np.triu(self.w)]):
            with self.assertRaises(ValueError):
                packed_information(self.edges, bad)


class ArchiveTests(unittest.TestCase):
    def test_resampled_examples(self):
        for name in VIRAL:
            _, data, _ = measurements(name)
            with np.load(ARCHIVE / f"{name}.npz") as f:
                h, count = curvature(f["anchor"], f["query"], data["loops"][0]["transform"])
                self.assertGreaterEqual(count, 80)
                np.testing.assert_allclose(f["h"][0], h, atol=1e-8)

    def test_decision_and_old_streams(self):
        scores = rows(ARCHIVE / "scores.csv")
        self.assertEqual(len(scores), len(CASES) * len(POLICIES) * len(VIRAL))
        self.assertEqual(verdict(scores), json.loads((ARCHIVE / "decision.json").read_text()))
        prev = {
            (r["name"], r["case"]): r
            for r in rows(BOUNDED / "scores.csv")
            if r["gate"] == "pair" and r["mode"] == "bounded"
        }
        for r in scores:
            if r["policy"] == "pair" and r["case"] != "down":
                old = prev[r["name"], r["case"]]
                self.assertEqual(r["inserted"], old["inserted"])
                self.assertAlmostEqual(float(r["rmse_m"]), float(old["rmse_m"]), places=7)
        with self.assertRaises(ValueError):
            verdict(scores[1:])

    def test_component_decomposition(self):
        summary = {(s["name"], s["case"], s["policy"]): s for s in rows(ARCHIVE / "scores.csv")}
        components = rows(ARCHIVE / "components.csv")
        self.assertEqual(len(components), len(VIRAL) * 4 * 3)
        for r in components:
            expected = summary[r["name"], r["case"], r["policy"]]
            norm = np.hypot(float(r["xy_rmse_m"]), float(r["z_rmse_m"]))
            self.assertAlmostEqual(norm, float(expected["rmse_m"]), places=7)

    def test_vertical_replay(self):
        scores = rows(ARCHIVE / "scores.csv")
        with ThreadPoolExecutor(2) as pool:
            for name in VIRAL:
                stats, log, _ = replay(name, "vertical", *measurements(name), pool)
                self.assertEqual(len(log), len(rows(ARCHIVE / f"{name}.csv")))
                expected = [r for r in scores if r["name"] == name and r["case"] == "vertical"]
                for r, s in zip(stats, expected, strict=True):
                    self.assertEqual(r["policy"], s["policy"])
                    self.assertEqual(r["inserted"], int(s["inserted"]))
                    self.assertAlmostEqual(r["rmse_m"], float(s["rmse_m"]), delta=1e-5)
