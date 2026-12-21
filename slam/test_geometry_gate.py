"""Check the registration gate, the counterexample and the paired backend outcomes."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans, Surface, verify
from slam.geometry_report import confusion, decision, summary
from slam.geometry_structure import support
from slam.geometry_study import (
    ARCHIVE,
    GRAPHS,
    POLICIES,
    graph,
    measures,
    verified_trials,
)
from slam.graph import rotate
from slam.robust_report import rows, write
from slam.transfer_data import KITTI_TEST
from slam.transfer_loops import factors
from slam.yaw_study import KERNELS


class GeometryGate(unittest.TestCase):
    def setUp(self):
        samples = np.random.default_rng(3).uniform(-5, 5, (1600, 2))
        self.plane = np.c_[samples, np.zeros(len(samples))]
        points = np.vstack([np.roll(self.plane, k, axis=1) for k in range(3)])
        self.z = np.array([0.4, 0.3, 0.2, 0.15])
        self.left = Surface(points)
        self.right = Surface(rotate(points - self.z[:3], -self.z[3]))

    def test_inverse_and_immutable_proposal(self):
        original = self.z.copy()
        result = verify(self.left, self.right, self.z)
        self.assertTrue(result.accepted)
        self.assertLess(result.correction_m, 1e-8)
        np.testing.assert_array_equal(self.z, original)
        reverse = np.r_[rotate(-self.z[:3], -self.z[3]), -self.z[3]]
        self.assertTrue(verify(self.right, self.left, reverse).accepted)
        self.assertTrue(verify(self.left, self.right, self.z + [0, 0, 0, 2 * np.pi]).accepted)

    def test_fault_separation(self):
        result = verify(self.left, self.right, self.z + [0.9, 0.1, 0, 0])
        self.assertEqual(result.reason, "translation")
        self.assertAlmostEqual(result.correction_m, np.hypot(0.9, 0.1), places=4)
        result = verify(self.left, self.right, self.z + [0, 0, 0, 0.15])
        self.assertEqual(result.reason, "rotation")
        self.assertAlmostEqual(result.correction_deg, np.rad2deg(0.15), places=3)
        self.assertEqual(verify(self.left, self.right, self.z + [100, 0, 0, 0]).reason, "overlap")

    def test_invalid_and_degenerate(self):
        flat = Surface(self.plane)
        self.assertEqual(verify(flat, flat, np.zeros(4)).reason, "degenerate")
        self.assertEqual(verify(Surface(self.plane[:20]), flat, self.z).reason, "sparse")
        for bad in ([1.0, 2.0, 3.0], [0, 0, np.nan, 0]):
            with self.assertRaises(ValueError):
                verify(self.left, self.right, bad)

    def test_disjoint_neighbours_and_missing_context(self):
        data = graph("kitti07")
        with np.load(ARCHIVE / "kitti07.npz") as f:
            cache = dict(f)
        del cache["scan2"], cache["scan107"]
        gate = AdjacentScans(data, cache)
        _, base = factors(data, 0)
        kept, checks = gate.filter_edges(base)
        self.assertEqual(len(kept), len(base))
        self.assertTrue(all(a is b for a, b in zip(base, kept, strict=True)))
        self.assertEqual(len(checks), 1)
        for pair in ((0, 104), (3, 110), (3, 5)):
            self.assertEqual(gate.check(*pair, self.z).reason, "missing_context")
        with self.assertRaises(ValueError):
            gate.check(2, 2, self.z)
        cache["stamps"][0] += 1.0
        with self.assertRaises(ValueError):
            AdjacentScans(data, cache)

    def test_known_distractor(self):
        row = next(
            r
            for r in rows(ARCHIVE / "candidates.csv")
            if (r["sequence"], r["start"], r["end"]) == ("kitti07", "66", "92")
        )
        self.assertGreater(float(row["error_m"]), 150.0)
        z = np.array([float(row[k]) for k in ("x", "y", "z", "yaw")])
        with np.load(ARCHIVE / "kitti07.npz") as cache:
            gate = AdjacentScans(graph("kitti07"), cache)
            self.assertEqual(int(gate.check(66, 92, z).accepted), int(row["verified"]))
            recorded = next(
                r
                for r in rows(ARCHIVE / "structure.csv")
                if r["sequence"] == "kitti07" and r["edge"] == "66-92"
            )
            self.assertAlmostEqual(
                support(gate, 66, 92, z)["wall_overlap"], float(recorded["wall_overlap"]), places=5
            )
            self.assertEqual(recorded["wall_pass"], "1")


class PublishedGeometry(unittest.TestCase):
    def test_every_frozen_measurement(self):
        for name in KITTI_TEST:
            data = graph(name)
            _, edges = factors(data, 0)
            expected = rows(ARCHIVE / f"{name}-checks.csv")
            self.assertEqual(len(expected), 39 * len(data["loops"]))
            with np.load(ARCHIVE / f"{name}.npz") as cache:
                gate = AdjacentScans(data, cache)
                for row, stored in zip(measures(gate, edges), expected, strict=True):
                    for key in (
                        "edge",
                        "reason",
                        "verified",
                        "center_pass",
                        "bias_m",
                        "angle_deg",
                        "yaw_deg",
                    ):
                        self.assertEqual(str(row[key]), stored[key])
                    for key in ("center", "overlap", "correction_m", "correction_deg"):
                        self.assertAlmostEqual(row[key], float(stored[key]), delta=1e-5)
                    self.assertEqual(
                        int(stored["accurate"]),
                        int(float(stored["error_m"]) <= 0.5 and float(stored["error_deg"]) <= 3.0),
                    )

    def test_paired_grid_and_previous_baseline(self):
        total = 0
        for name in KITTI_TEST:
            data = graph(name)
            raw, edges = factors(data, 0)
            records = rows(ARCHIVE / f"{name}-checks.csv")
            actual = rows(ARCHIVE / f"{name}-solves.csv")
            total += len(actual)
            prior = {
                (r["edge"], r["bias_m"], r["angle_deg"], r["kernel"]): r
                for r in rows(GRAPHS / f"{name}.csv")
                if r["model"] == "motion" and r["drift"] == "0"
            }
            actual = iter(actual)
            for case, trial in verified_trials(edges, records):
                self.assertEqual(sum(not e.loop for e in trial), len(raw) - 1)
                self.assertIn(case["policy"], POLICIES)
                for kernel in KERNELS:
                    r = next(actual)
                    self.assertEqual(kernel, r["kernel"])
                    self.assertEqual(int(r["matches"]), len(raw))
                    for k, v in case.items():
                        self.assertEqual(str(v), r[k])
                    if case["policy"] == "unchanged" and case["yaw_deg"] == 0:
                        ref = prior.pop((r["edge"], r["bias_m"], r["angle_deg"], kernel))
                        for k in ("ate_rmse_m", "ate_p95_m", "rpe_m", "rpe_deg"):
                            self.assertEqual(ref[k], r[k])
            self.assertIsNone(next(actual, None))
            self.assertFalse(prior)
            with self.assertRaises(ValueError):
                list(verified_trials(edges, records[::-1]))
        self.assertEqual(total, 1152)

    def test_rebuild(self):
        with tempfile.TemporaryDirectory() as tmp:
            for file, stream in (("summary", summary(ARCHIVE)), ("confusion", confusion(ARCHIVE))):
                dest = Path(tmp) / f"{file}.csv"
                write(dest, stream)
                self.assertEqual(rows(dest), rows(ARCHIVE / dest.name))
        self.assertEqual(decision(ARCHIVE), json.loads((ARCHIVE / "decision.json").read_text()))
        candidates = rows(ARCHIVE / "candidates.csv")
        self.assertEqual(len(candidates), 144)
        self.assertEqual(sum(int(r["icp"]) for r in candidates), 78)
        for r in candidates:
            if r["icp"] == "0":
                self.assertEqual((r["accurate"], r["reason"], r["verified"]), ("", "icp", "0"))
            else:
                self.assertEqual(
                    int(r["accurate"]), int(float(r["error_m"]) <= 0.50 and float(r["error_deg"]) <= 3.0)
                )
