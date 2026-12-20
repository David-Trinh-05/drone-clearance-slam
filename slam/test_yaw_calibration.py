"""Offline checks of the held-out protocol without downloading a KITTI recording."""

import itertools
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import Edge
from slam.loop_stress import AMPLITUDES, BEARINGS, cases
from slam.native_graph import solve
from slam.robust_report import rows, write
from slam.robust_study import loop_weights
from slam.transfer_data import KITTI_TEST
from slam.transfer_loops import factors
from slam.yaw_distance import segments
from slam.yaw_failure import audit, components
from slam.yaw_model import (
    ARCHIVE,
    FLOOR,
    MODELS,
    fit,
    rates,
    reweight,
    sigmas,
    yaw_errors,
)
from slam.yaw_report import calibration, decide, diagnostics, summary
from slam.yaw_study import KERNELS, inputs, model


class NoiseModel(unittest.TestCase):
    def test_shrinkage_and_limit(self):
        params = fit([0.001, 0.003], [4.99, 5.0])
        self.assertEqual(params["turn_count"], 1)
        self.assertAlmostEqual(params["pooled_rad"] ** 2, 5e-6, places=12)
        self.assertAlmostEqual(params["turn_rad"] ** 2, 59e-6 / 11, places=12)
        self.assertAlmostEqual(params["low_rad"] ** 2, 51e-6 / 11, places=12)
        np.testing.assert_allclose(
            sigmas(params, "motion", np.array([4.99, 5.0])), [params["low_rad"], params["turn_rad"]]
        )
        self.assertEqual(fit([0], [0])["turn_rad"], FLOOR)
        self.assertAlmostEqual(fit([0.01], [1])["turn_rad"], 0.01)
        with self.assertRaises(ValueError):
            fit([np.nan], [1])
        with self.assertRaises(ValueError):
            fit([], [])

    def test_projection_and_wrap(self):
        heading = np.deg2rad([179.0, -179.0, -173.0])
        raw = np.column_stack((np.zeros((3, 3)), heading))
        np.testing.assert_allclose(rates(raw, [0.0, 0.5, 1.5]), [4.0, 6.0])
        for t in ([0.0, 0.0, 1.0], [0.0, 2.0, 1.0], [0.0, np.nan, 3.0]):
            with self.assertRaises(ValueError):
                rates(raw, t)
        tilt = Rotation.from_euler("YX", [[0.2, -0.1], [0.3, 0.1], [0.2, -0.1]])
        global_rotation = Rotation.from_rotvec([0.3, -0.5, 0.1])
        truth = global_rotation * Rotation.from_euler("z", heading + [0.0, 0.01, 0.01]) * tilt
        data = {"odom": raw, "tilt": tilt.as_quat()}
        np.testing.assert_allclose(yaw_errors(data, truth), [-0.01, 0.0], atol=1e-12)
        with self.assertRaises(ValueError):
            yaw_errors(data, truth[:2])

    def test_reweight_only_yaw(self):
        chain = Edge(0, 1, np.arange(4.0), np.array([1.0, 2.0, 3.0, 0.03]))
        loop = Edge(0, 2, np.ones(4), np.ones(4), True)
        second = Edge(1, 2, np.zeros(4), np.ones(4))
        out = reweight([second, loop, chain], [0.002, 0.001])
        self.assertIs(out[1], loop)
        np.testing.assert_array_equal(out[2].sigma, [1.0, 2.0, 3.0, 0.002])
        self.assertEqual(out[0].sigma[3], 0.001)
        self.assertEqual(chain.sigma[-1], 0.03)
        for bad in ([], [-1.0], [float("inf")]):
            with self.assertRaises(ValueError):
                reweight([chain], bad)

    def test_quality_and_segments(self):
        stats = calibration(np.array([0.0, 2.0]), np.ones(2))
        self.assertAlmostEqual(stats["nll"], 0.5 * np.log(2 * np.pi) + 1.0)
        self.assertEqual(stats["inside_95"], 1)
        self.assertEqual(stats["mean_z2"], 2.0)
        path = np.array([[0.0, 0.0], [3.0, 4.0], [3.0, 4.0], [3.0, 10.0]])
        i, j, d = segments(path, 5.0)
        np.testing.assert_array_equal(i, [0, 1, 2])
        np.testing.assert_array_equal(j, [1, 3, 3])
        np.testing.assert_array_equal(d, [5.0, 6.0, 6.0])
        self.assertEqual(len(segments(path, 12.0)[0]), 0)

    def test_decision_requires_both_routes(self):
        scores, quality = [], []
        for name in KITTI_TEST:
            for method in ("motion", "pooled"):
                quality.append(
                    {"sequence": name, "group": "all", "model": method, "nll": int(method == "pooled")}
                )
                for bias in (0.0, 2.0):
                    scores.append(
                        {
                            "sequence": name,
                            "kernel": "switch",
                            "drift": "0",
                            "model": method,
                            "bias_m": bias,
                            "mean_ate_m": 1.0 if method == "motion" else 1.1,
                            "worst_ate_m": 1.2,
                        }
                    )
        self.assertEqual(decide(scores, quality)["promotion_criteria"], "pass")
        self.assertEqual(decide(scores[:4], quality)["promotion_criteria"], "inconclusive")
        scores[-1]["worst_ate_m"] = 1.19
        self.assertEqual(decide(scores, quality)["promotion_criteria"], "fail")
        scores[-1]["worst_ate_m"] = 1.2
        quality[-1]["nll"] = 0.0
        self.assertEqual(decide(scores, quality)["promotion_criteria"], "fail")

    def test_holdout_boundary(self):
        self.assertEqual(model()["sequence"], "kitti06")
        self.assertEqual(set(KITTI_TEST), {"kitti05", "kitti07"})
        with self.assertRaises(ValueError):
            inputs(ARCHIVE, "kitti06")


class PublishedYawStudy(unittest.TestCase):
    def test_complete_paired_grid(self):
        for name in KITTI_TEST:
            graph = json.loads((ARCHIVE / f"{name}.json").read_text())
            self.assertEqual(graph["name"], name)
            raw, edges = factors(graph, 0)
            samples = rows(ARCHIVE / f"{name}-edges.csv")
            self.assertEqual(len(samples), len(raw) - 1)
            np.testing.assert_allclose(
                [float(x["rate_dps"]) for x in samples], rates(raw, graph["stamps"]), atol=1e-9
            )
            labels = {f"{e.start}-{e.end}" for e in edges if e.loop}
            faults = set(itertools.product(labels, AMPLITUDES, BEARINGS)) | {("clean", 0.0, 0)}
            data = rows(ARCHIVE / f"{name}.csv")
            self.assertEqual(len(data), len(faults) * 2 * len(MODELS) * len(KERNELS))
            self.assertEqual({int(r["matches"]) for r in data}, {len(raw)})
            self.assertEqual(len({r["pairs"] for r in data}), 1)
            for d, kernel, method in itertools.product(("0", "1"), KERNELS, MODELS):
                group = [r for r in data if (r["drift"], r["kernel"], r["model"]) == (d, kernel, method)]
                self.assertEqual(
                    {(r["edge"], float(r["bias_m"]), int(r["angle_deg"])) for r in group}, faults
                )
                for r in group:
                    self.assertTrue(
                        np.isfinite([float(r[k]) for k in ("ate_rmse_m", "rpe_m", "rpe_deg")]).all()
                    )
                    self.assertEqual(bool(r["weight"]), r["edge"] != "clean")

    def test_report_rebuild(self):
        with tempfile.TemporaryDirectory() as tmp:
            for file, records in (("summary", summary(ARCHIVE)), ("quality", diagnostics(ARCHIVE))):
                path = Path(tmp) / f"{file}.csv"
                write(path, records)
                self.assertEqual(rows(path), rows(ARCHIVE / path.name))
        result = decide(rows(ARCHIVE / "summary.csv"), rows(ARCHIVE / "quality.csv"))
        self.assertEqual(result, json.loads((ARCHIVE / "decision.json").read_text()))

    def test_cost_audit(self):
        graph = json.loads((ARCHIVE / "kitti07.json").read_text())
        raw, edges = factors(graph, 0)
        # With the only switch at zero, raw odometry attains the exact constrained minimum.
        self.assertAlmostEqual(components(raw, raw, edges, 0.0)["total"], 8.0)
        stored = rows(ARCHIVE / "failure.csv")
        cases07 = [
            r
            for r in rows(ARCHIVE / "kitti07.csv")
            if r["kernel"] == "switch"
            and r["model"] == "motion"
            and r["drift"] == "0"
            and r["bias_m"] == "2.0"
        ]
        worst = max(cases07, key=lambda r: float(r["ate_rmse_m"]))
        self.assertEqual(worst["angle_deg"], "225")
        for result, row in zip(audit(graph), stored, strict=True):
            for key in ("weight", "total", "peak_shift_m"):
                self.assertAlmostEqual(result[key], float(row[key]), delta=1e-4)
            self.assertLess(result["total"], 8.0)
            if result["bias_m"] == 2.0:
                match = next(r for r in cases07 if int(r["angle_deg"]) == result["angle_deg"])
                self.assertAlmostEqual(result["weight"], float(match["weight"]), delta=1e-4)

    def test_one_fault_per_route(self):
        for name in KITTI_TEST:
            graph = json.loads((ARCHIVE / f"{name}.json").read_text())
            raw, base = factors(graph, 0)
            speed = rates(raw, graph["stamps"])
            data = rows(ARCHIVE / f"{name}.csv")
            for method in MODELS:
                edges = reweight(base, sigmas(model(), method, speed))
                last, size, angle, trial = list(cases(edges))[-1]
                if last < 0:
                    continue
                for kernel in KERNELS:
                    out, _, switches = solve(
                        raw, trial, method="batch-qr", kernel=kernel, return_switches=True
                    )
                    label = f"{edges[last].start}-{edges[last].end}"
                    r = next(
                        r
                        for r in data
                        if r["model"] == method
                        and r["kernel"] == kernel
                        and r["edge"] == label
                        and r["drift"] == "0"
                        and int(r["angle_deg"]) == angle
                        and float(r["bias_m"]) == size
                    )
                    self.assertAlmostEqual(
                        loop_weights(out, trial, kernel, switches)[last], float(r["weight"]), delta=1e-4
                    )
