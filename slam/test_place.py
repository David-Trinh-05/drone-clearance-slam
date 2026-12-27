"""Independent checks of indexing, yaw direction, calibration and KITTI failure cases."""

import json
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

from slam.place_data import ARCHIVE, ROUTES
from slam.place_history import prior_support
from slam.place_index import (
    PlaceIndex,
    context_feature,
    context_match,
    encode,
    similarities,
    spectrum,
    yaw_deg,
)
from slam.place_registration import grid_seed, register, score, transform
from slam.place_report import report
from slam.place_study import fit, index_for, run, truth
from slam.robust_report import rows


class PlaceTests(unittest.TestCase):
    def test_streaming_context_matches_batch_with_ties_and_exclusion(self):
        rng = np.random.default_rng(51)
        scans = [rng.uniform(-10, 10, (180, 3)) for _ in range(57)]
        scans[7] = scans[1]
        scans[30] = scans[1]
        stamps = np.arange(len(scans), dtype=float)
        features = [context_feature(s) for s in scans]
        index = PlaceIndex(stamps, *map(np.stack, zip(*(encode(s) for s in scans))))
        for j in range(len(scans)):
            expected = index.query(j, ("context",)).get("context")
            actual = context_match(stamps[: j + 1], features[: j + 1], j)
            if expected is None:
                self.assertIsNone(actual)
                continue
            for field in ("indices", "scores", "shifts"):
                np.testing.assert_array_equal(getattr(actual, field), getattr(expected, field))
        with self.assertRaises(ValueError):
            context_match(stamps, features[:-1], 1)

    def test_encoding_boundaries(self):
        image, _ = encode([[2, 0, 1], [2, 0, 2], [80, 0, 8], [0, 0, 8], [1, -1e-3, -1], [5, 0, -4]])
        self.assertEqual(image[0, 0], 4)
        self.assertEqual(image[0, -1], 1)
        self.assertEqual(np.count_nonzero(image), 2)
        with self.assertRaises(ValueError):
            encode([[np.nan, 1, 1]])

    def test_fft_against_explicit_sector_matching(self):
        rng = np.random.default_rng(42)
        a, b = rng.random((2, 20, 60))
        a[:, ::3] = 0
        b[:, ::7] = 0
        actual = similarities(spectrum(a[None]), spectrum(b))[0]
        expected = []
        for k in range(60):
            v = np.roll(b, k, axis=1)
            norms = np.linalg.norm(v, axis=0) * np.linalg.norm(a, axis=0)
            mask = norms > 0
            expected.append(np.mean(np.sum(a * v, axis=0)[mask] / norms[mask]))
        np.testing.assert_allclose(actual, expected, atol=1e-9, rtol=0)
        self.assertEqual(similarities(spectrum(a[None]), spectrum(b * 0)).max(), 0)
        for k in (-29, -1, 0, 1, 18, 30):
            shifted = np.roll(a, -k, axis=1)
            result = similarities(spectrum(a[None]), spectrum(shifted))[0]
            self.assertEqual(yaw_deg(result.argmax()), (k * 6 + 180) % 360 - 180)
            self.assertEqual(result.max(), 1.0)

    def test_past_only_and_deterministic_ties(self):
        images = np.ones((6, 20, 60))
        h = np.ones((6, 100))
        times = [0, 1, 19.999, 20, 21, 22]
        index = PlaceIndex(times, images, h)
        self.assertFalse(index.query(2))
        self.assertEqual(index.query(3)["context"].indices.tolist(), [0])
        for rank in index.query(4).values():
            self.assertEqual(rank.indices.tolist(), [0, 1])
        images[5] = 0
        prefix = PlaceIndex(times[:5], images[:5], h[:5])
        for m, r in prefix.query(4).items():
            np.testing.assert_array_equal(index.query(4)[m].scores, r.scores)
        with self.assertRaises(ValueError):
            PlaceIndex([1, 1], images[:2], h[:2])
        with self.assertRaises(ValueError):
            index.query(-1)

    def test_calibration_excludes_other_routes_and_preserves_ties(self):
        data = [{"method": "context", "first_hit": 1, "route": "06", "score": 0.9} for _ in range(5)]
        data.extend([{**data[0], "score": 0.7, "first_hit": i} for i in (1, 0)])
        self.assertEqual(fit(data)["threshold"], 0.9)
        with self.assertRaises(ValueError):
            fit(data + [{**data[0], "route": "09"}])

    def test_pose_direction_and_wrapping(self):
        a = np.random.default_rng(17).uniform([-8, -8, 0], [8, 8, 1], (200, 3))
        move = transform(90, (2.5, -4.5))
        b = (a - move[:3, 3]) @ move[:3, :3]
        np.testing.assert_allclose(grid_seed(a, b, 90), move, atol=1e-10)
        self.assertEqual(score(transform(179, (0.5, 0)), transform(-179))["accurate"], 1)
        self.assertEqual(score(transform(179, (0.51, 0)), transform(-179))["accurate"], 0)
        self.assertTrue(prior_support((12, -174), (10, 174)))
        self.assertFalse(prior_support((12, -174), (12, 174)))


class PublishedPlaces(unittest.TestCase):
    def test_rebuild_all_queries(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            run(ARCHIVE, folder)
            shutil.copy(ARCHIVE / "registration.csv", folder)
            result = report(folder)
            self.assertEqual(result, json.loads((ARCHIVE / "decision.json").read_text()))
            self.assertFalse(result["recommend_operating_point"])
            self.assertEqual(result["hits_at_1"], {"context": 37, "radial": 19})
            for table in ("aliases", "queries", "operating", "summary", "history", "poses"):
                saved = rows(ARCHIVE / f"{table}.csv")
                rebuilt = rows(folder / f"{table}.csv")
                for a, b in zip(saved, rebuilt, strict=True):
                    for k in a:
                        if (
                            k
                            in {
                                "score",
                                "pair_score",
                                "winner_score",
                                "median_yaw_deg",
                                "p95_yaw_deg",
                                "yaw_error_deg",
                                "nearest_m",
                                "distance_m",
                                "separation_m",
                                "winner_m",
                            }
                            and a[k]
                        ):
                            self.assertAlmostEqual(float(a[k]), float(b[k]), places=6)
                        else:
                            self.assertEqual(a[k], b[k])

    def test_pose_controls_and_three_distractors(self):
        trial = rows(ARCHIVE / "registration.csv")
        with np.load(ARCHIVE / "examples.npz") as f:
            for n, i, j in [("08", 76, 145), ("07", 66, 92), ("00", 12, 56), ("00", 58, 156)]:
                index = index_for(ARCHIVE, n)
                r = index.query(j, ("context",))["context"]
                self.assertEqual(r.indices[0], i)
                a, b = (f[f"{n}_{k}"].astype(float) for k in (i, j))
                np.testing.assert_allclose(spectrum(encode(b)[0]), index.bank[j], atol=1e-9)
                matches = register((a, b, yaw_deg(r.shifts[0])))
                target = [v for v in trial if v["route"] == n and int(v["query"]) == j]
                xyz, rot = truth(ARCHIVE, n, index.times)
                expected = np.eye(4)
                expected[:3, :3] = (rot[i].inv() * rot[j]).as_matrix()
                expected[:3, 3] = rot[i].inv().apply(xyz[j] - xyz[i])
                for (_, fit_result), stored in zip(matches, target, strict=True):
                    self.assertEqual(fit_result is not None, int(stored["passed_icp"]))
                    if fit_result:
                        errors = score(fit_result[0], expected)
                        self.assertAlmostEqual(errors["error_m"], float(stored["error_m"]), places=5)
                        self.assertEqual(errors["accurate"], int(stored["accurate"]))
                self.assertEqual(target[-1]["accurate"], "1" if n == "08" else "0")

    def test_denominators(self):
        q = rows(ARCHIVE / "queries.csv")
        self.assertEqual(len(q), 7010)
        self.assertEqual(len(rows(ARCHIVE / "registration.csv")), 1413)
        self.assertEqual(len(rows(ARCHIVE / "timing.csv")), 1402)
        for n in ROUTES:
            a = [r for r in q if r["route"] == n and r["method"] == "context"]
            for r in a:
                self.assertLess(int(r["best"]), int(r["eligible"]))
                self.assertEqual(int(r["first_hit"]) == 1, float(r["distance_m"]) <= 8.0)
                self.assertEqual(int(r["revisit"]), float(r["nearest_m"]) <= 8.0)
