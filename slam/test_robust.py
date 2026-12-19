"""Dataset-free regression tests for the four backends and the published experiment."""

import itertools
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import Edge, relative
from slam.loop_stress import AMPLITUDES, BEARINGS, cases, innovation, predictions
from slam.native_graph import solve
from slam.robust_report import ARCHIVE, frozen, rows, summary, write
from slam.robust_study import KERNELS, SEQUENCES, loop_weights, pose_metrics
from slam.transfer_data import SETTINGS
from slam.transfer_loops import project, rigid, yaw


class Geometry(unittest.TestCase):
    def test_rigid_and_tilt(self):
        points = np.array([[1, 0, 0], [0, 2, 0], [1, 1, 2], [1, 1, 1.0]])
        r = Rotation.from_euler("ZYX", [[3.1, -0.3, 0.2], [-3.1, 0.15, 0.5]])
        xyz = np.array([[0.0, 1.0, 2.0], [2.0, 3.0, 4.0]])
        target = r[0].inv().apply(r[1].apply(points) + xyz[1] - xyz[0])
        transform = rigid(points, target)
        np.testing.assert_allclose(points @ transform[:3, :3].T + transform[:3, 3], target, atol=1e-12)
        tilt = Rotation.from_euler("z", -yaw(r)) * r
        raw = np.c_[xyz, yaw(r)]
        np.testing.assert_allclose(project(transform, tilt[0], tilt[1]), relative(*raw), atol=1e-12)

    def test_metrics(self):
        xyz = np.array([[1.0, 1.0, 0.0], [1.0, 2.0, 0.0], [3.0, 3.0, 2.0], [4.0, 5.0, 0.0]])
        rot = Rotation.from_euler("x", [0.1, 0.4, 0.9, 1.0])
        change = Rotation.from_rotvec([0.3, -0.2, -0.5])
        scores = pose_metrics(np.arange(4.0), xyz, rot, change.apply(xyz) + 2, change * rot)
        self.assertEqual(scores["pairs"], 3)
        for k in ("ate_rmse_m", "rpe_m", "rpe_deg"):
            self.assertLess(scores[k], 1e-11)
        other = xyz.copy()
        other[-1, 0] += 1.0
        scores = pose_metrics(np.arange(4.0), xyz, rot, other, rot)
        self.assertAlmostEqual(scores["rpe_m"], 1 / np.sqrt(3))
        for t in ([0.0, 0.0, 1.0, 2.0], [0.0, 2.0, 4.0, 6.0]):
            with self.assertRaises(ValueError):
                pose_metrics(np.asarray(t), xyz, rot, xyz, rot)


class RobustSolver(unittest.TestCase):
    def setUp(self):
        self.raw = np.zeros((3, 4))
        self.raw[:, 0] = np.arange(3.0)
        self.chain = [Edge(i, i + 1, np.array([1.0, 0.0, 0.0, 0.0]), np.full(4, 0.08)) for i in (0, 1)]

    def loop(self, bias):
        return Edge(0, 2, np.array([2.0 + bias, 0.0, 0.0, 0.0]), np.full(4, 0.04), True)

    def test_single_outlier(self):
        edges = self.chain + [self.loop(1.0)]
        result, _, switches = solve(self.raw, edges, kernel="switch", return_switches=True)
        q = ((result[2, 0] - result[0, 0] - 3.0) / 0.04) ** 2
        self.assertAlmostEqual(switches[0], 16 / (16 + q), delta=1e-4)
        self.assertLess(abs(result[2, 0] - 2), 0.01)
        with self.assertRaises(ValueError):
            solve(self.raw, edges, method="isam2", kernel="switch")
        with self.assertRaises(ValueError):
            solve(self.raw, edges, attitudes=Rotation.identity(3), kernel="switch")
        with self.assertRaises(ValueError):
            solve(self.raw, self.chain, kernel="typo")

    def test_switch_order_and_weights(self):
        for order in ([0.0, 4.0], [4.0, 0.0]):
            edges = self.chain + [self.loop(b) for b in order]
            result, timing, s = solve(
                self.raw, edges, method="batch-qr", kernel="switch", repeats=2, return_switches=True
            )
            self.assertEqual(timing.shape, (2, 3))
            self.assertGreater(s[order.index(0.0)], 0.99)
            self.assertLess(s[order.index(4.0)], 0.01)
            np.testing.assert_allclose(list(loop_weights(result, edges, "switch", s).values()), s * s)
        for k, expected in zip(KERNELS[:3], [1.0, 0.2, 0.16]):
            self.assertAlmostEqual(loop_weights(self.raw, [self.loop(0.32)], k, [])[0], expected)

    def test_recordings(self):
        for name in SEQUENCES:
            _, raw, edges = frozen(ARCHIVE, name)
            tests = list(cases(edges))
            for target, _, _, changed in [tests[0], tests[-1]]:
                for kernel in KERNELS:
                    poses, _, s = solve(raw, changed, method="batch-qr", kernel=kernel, return_switches=True)
                    np.testing.assert_allclose(poses[0], raw[0], atol=1e-6)
                    weights = loop_weights(poses, changed, kernel, s)
                    key = "clean" if target < 0 else f"{edges[target].start}-{edges[target].end}"
                    match = next(
                        row
                        for row in rows(ARCHIVE / f"{name}.csv")
                        if row["kernel"] == kernel
                        and row["edge"] == key
                        and row["drift"] == "0"
                        and (target < 0 or (row["angle_deg"], row["bias_m"]) == ("315", "2.0"))
                    )
                    self.assertAlmostEqual(min(weights.values()), float(match["min_weight"]), delta=1e-4)


class PublishedGrid(unittest.TestCase):
    def test_grid_and_references(self):
        audit = rows(ARCHIVE / "loops.csv")
        self.assertEqual(len(audit), 16)
        count = 0
        for name in SEQUENCES:
            _, raw, edges = frozen(ARCHIVE, name)
            predicted = predictions(edges, len(raw))
            keys = {f"{edges[i].start}-{edges[i].end}" for i in predicted}
            for i, pred in predicted.items():
                e = edges[i]
                record = next(r for r in audit if r["sequence"] == name and r["edge"] == f"{e.start}-{e.end}")
                self.assertAlmostEqual(float(record["innovation"]), innovation(pred, e), places=7)
            data = rows(ARCHIVE / f"{name}.csv")
            count += len(data)
            expected = set(itertools.product(keys, AMPLITUDES, BEARINGS)) | {("clean", 0.0, 0)}
            self.assertEqual(len(data), len(expected) * 8)
            self.assertEqual(len({(r["matches"], r["pairs"]) for r in data}), 1)
            for d, kernel in itertools.product(("0", "1"), KERNELS):
                group = [r for r in data if r["drift"] == d and r["kernel"] == kernel]
                self.assertEqual(
                    {(r["edge"], float(r["bias_m"]), int(r["angle_deg"])) for r in group}, expected
                )
                clean = float(next(r["ate_rmse_m"] for r in group if r["edge"] == "clean"))
                for r in group:
                    self.assertAlmostEqual(float(r["ate_rmse_m"]) - clean, float(r["delta_m"]), places=8)
                    self.assertEqual(bool(r["rpe_m"] and r["rpe_deg"]), name in SETTINGS)
                    self.assertEqual(bool(r["displacement_m"]), name not in SETTINGS)
                    self.assertGreater(float(r["wall_ms"]), 0)
            if name not in SETTINGS:
                old = rows(Path("results/slam/stress") / f"{name}.csv")
                reference = {
                    (r["drift"], r["edge"], r["bias_m"], r["angle_deg"], r["method"]): r for r in old
                }
                for r in data:
                    if r["kernel"] in ("gaussian", "cauchy"):
                        p = reference[tuple(r[k] for k in ("drift", "edge", "bias_m", "angle_deg", "kernel"))]
                        self.assertAlmostEqual(float(p["ate_rmse_m"]), float(r["ate_rmse_m"]), delta=1e-7)
        self.assertEqual(count, 4136)

    def test_sensitivity(self):
        data = rows(ARCHIVE / "yaw.csv")
        main = {
            (r["edge"], r["angle_deg"]): r
            for r in rows(ARCHIVE / "kitti06.csv")
            if r["drift"] == "0" and r["kernel"] == "switch" and r["bias_m"] in ("0.0", "2.0")
        }
        self.assertEqual(len(data), 132)
        for scale in ("1.0", "0.5", "0.25", "0.1"):
            group = {(r["edge"], r["angle_deg"]): r for r in data if r["yaw_scale"] == scale}
            self.assertEqual(set(group), set(main))
            if scale == "1.0":
                for key, row in group.items():
                    for metric in ("ate_rmse_m", "innovation", "weight"):
                        self.assertEqual(row[metric], main[key][metric])

    def test_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "summary.csv"
            write(path, summary(ARCHIVE))
            self.assertEqual(rows(path), rows(ARCHIVE / "summary.csv"))
