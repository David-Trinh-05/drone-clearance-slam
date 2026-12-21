"""Regression tests for missing reference coverage, transfer and graph replay."""

import json
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.cross_data import ARCHIVE, ROUTES, TRANSFER, covered, graph
from slam.cross_front import AXES, PLACE
from slam.cross_study import counts, distances, passed, position_errors, primary
from slam.robust_report import rows


class CrossTests(unittest.TestCase):
    def test_coverage(self):
        times = np.array([10.0, 10.25, 10.51, 10.61])
        np.testing.assert_array_equal(
            covered(times, np.array([9.9, 10, 10.2, 10.3, 10.58, 11])),
            [False, True, True, False, True, False],
        )
        with self.assertRaises(ValueError):
            covered(times[::-1], 10.2)

    def test_unknown_is_neither_a_hit_nor_a_miss(self):
        t = {
            "stamps": np.array([0.0, 1.0, 2.0, 21.0]),
            "valid": np.array([False, True, True, True]),
            "xyz": np.array([[0.0, 0, 0], [0, 0, 0], [1, 0, 0]]),
        }
        r = {"i": 0, "j": 3, "context": "0 1", "radial": "1 0", "score": 0.8, "selected": 1}
        labels = list(distances(t, [r]))
        x = next(counts("sample", [r], labels, 8))
        self.assertEqual((x["opportunities"], x["context"], x["context5"]), (1, 0, 1))
        self.assertEqual((x["unknown"], x["hits"], x["misses"]), (1, 0, 0))
        with self.assertRaises(ValueError):
            list(distances(t, [dict(r, radial="1 2")]))

    def test_rotating_prism_and_rigid_alignment(self):
        rot = Rotation.from_euler("zyx", [[0, 0, 0], [1, 0.1, 0], [2, 0, 0.3], [3, 0.1, 0]])
        poses = np.tile(np.eye(4), (4, 1, 1))
        poses[:, :3, :3] = rot.as_matrix()
        poses[:, :3, 3] = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]
        truth = poses[:, :3, 3] + rot.apply(PRISM_IN_BODY)
        t = {
            "poses": poses,
            "stamps": np.arange(4),
            "valid": np.ones(4, dtype=bool),
            "xyz": Rotation.from_euler("y", 1).apply(truth) + [2, 3, 5],
        }
        data = graph(t)
        err = position_errors("eee_02", data["odom"], data, t)
        self.assertLess(max(err), 1e-10)
        t["xyz"] *= 2
        self.assertGreater(max(position_errors("eee_02", data["odom"], data, t)), 0.3)

    def test_acceptance_boundary(self):
        self.assertTrue(passed(19, 1, 1, 1))
        self.assertFalse(passed(0, 0, 1, 1))
        self.assertFalse(passed(18, 1, 1, 0.5))
        self.assertFalse(passed(19, 1, 1, 1.00001))

    def test_same_kitti_proposals(self):
        old = rows(PLACE / "queries.csv")
        for name in ("kitti06", "kitti00"):
            expected = [
                (r["query"], r["best"], r["score"], r["accepted"])
                for r in old
                if r["method"] == "context" and r["route"] == name[-2:]
            ]
            actual = [(r["j"], r["i"], r["score"], r["selected"]) for r in rows(ARCHIVE / f"{name}.csv")]
            self.assertEqual(expected, actual)

    def test_reconstruct_all_counts_and_main_graphs(self):
        summary = rows(ARCHIVE / "stages.csv")
        result = json.loads((ARCHIVE / "decision.json").read_text())
        self.assertFalse(result["passed"])
        for name in ROUTES:
            records = rows(ARCHIVE / f"{name}.csv")
            with np.load(ARCHIVE / f"{name}.npz") as f:
                track = dict(f)
            stamps = track["stamps"]
            self.assertEqual(
                [int(r["j"]) for r in records], np.flatnonzero(stamps - stamps[0] >= 20).tolist()
            )
            for r in records:
                self.assertEqual(bool(int(r["icp"])), all(r[k] for k in AXES))
                self.assertLessEqual(int(r["icp"]), int(r["selected"]))
                self.assertEqual(int(r["both"]), int(r["geometry"]) * int(r["temporal"]))
                self.assertEqual(int(r["motion"]), int(r["both"]) * (int(r["cycles"] or 0) >= 3))
            labels = list(distances(track, records))
            actual = [
                {k: str(v) for k, v in row.items()}
                for radius in (2, 8)
                for row in counts(name, records, labels, radius)
            ]
            self.assertEqual(actual, [r for r in summary if r["name"] == name])
            d = result["routes"][name]
            self.assertEqual(d["transfer"], name in TRANSFER)
            after = primary(name, track, records)
            base = primary(name, track, [])
            self.assertEqual(after["edges"], d["accepted"])
            self.assertAlmostEqual(after["rmse_m"], d["motion_m"], places=5)
            self.assertAlmostEqual(base["rmse_m"], d["odometry_m"], places=6)
            self.assertEqual(passed(d["hits"], d["misses"], base["rmse_m"], after["rmse_m"]), d["passed"])

    def test_all_conditions(self):
        report = rows(ARCHIVE / "trajectories.csv")
        self.assertEqual(len(report), 210)
        keys = set()
        for r in report:
            keys.add(tuple(r[k] for k in ("name", "drift", "stage", "noise", "kernel")))
            self.assertEqual(int(r["solved"]), int(r["edges"]) > 0)
            self.assertTrue(np.isfinite(float(r["rmse_m"])))
        self.assertEqual(len(keys), len(report))
