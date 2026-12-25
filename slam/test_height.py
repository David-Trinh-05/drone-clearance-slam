"""Exercise the return partition, vertical history and recorded acceptance criteria."""

import json
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.activation import DELAY, stream
from slam.cross_data import ALL_FLIGHTS, HOLDOUT, VALIDATION, VIRAL
from slam.deskew import Motion
from slam.graph import relative, rotate
from slam.height_check import Vote, estimate, patches
from slam.height_front import ARCHIVE, EXAMPLES
from slam.height_study import POLICIES, read_votes, replay, selections, verdict
from slam.observability_study import ARCHIVE as PREVIOUS
from slam.observability_study import CASES, measurements
from slam.robust_report import rows


class CheckTests(unittest.TestCase):
    def setUp(self):
        u, v = np.mgrid[-1:1:0.2, -1:1:0.2].reshape(2, -1)
        self.floor = np.c_[u, v, 0 * u]

    def test_point_partition_and_compatibility(self):
        motion = Motion(np.array([[0, 0, 0, 0, 0, 0, 0, 1], [0.05, 0.01, 0, 0, 0, 0, 0, 1]]))
        returns = np.array([[1.0, 2.0, 3.0], [1.02, 2.0, 3.0], [4.0, 2.0, 3.0], [4.0, 2.0, 3.0]])
        args = (returns, np.full(4, 50000000), 50000000, 0.05)
        original, _ = motion.compensate(*args)
        clouds, _ = motion.compensate(*args, reserve=True)
        self.assertNotIn("reserve", original)
        for key in original:
            np.testing.assert_array_equal(original[key], clouds[key])
        np.testing.assert_array_equal(clouds["resampled"], returns[[0, 2]].astype(np.float32))
        np.testing.assert_array_equal(clouds["reserve"], returns[[1, 3]].astype(np.float32))

    def test_rotation_and_sign(self):
        pose = np.array([0.2, -0.4, -0.7])
        query = rotate(self.floor - pose, -0.7)
        vote = estimate(patches(self.floor), patches(query), pose[:2], 0.7)
        self.assertEqual(vote.support, len(query))
        self.assertAlmostEqual(vote.height, -0.7)
        self.assertTrue(vote.accepts(-0.62))
        self.assertFalse(vote.accepts(-0.61999))
        self.assertFalse(vote.accepts(float("nan")))

    def test_sparse_ambiguous_and_duplicate(self):
        self.assertFalse(Vote(0.0, 29, 29, 0).reliable)
        self.assertTrue(Vote(0.0, 54, 30, 24).reliable)
        self.assertFalse(Vote(0.0, 55, 30, 25).reliable)
        a = self.floor.copy()
        a[::2, 2] = 0.5
        vote = estimate(a, self.floor, [0, 0], 0)
        self.assertEqual((vote.support, vote.runner), (50, 50))
        self.assertFalse(vote.reliable)
        duplicate = np.repeat(self.floor, 2, axis=0)
        self.assertEqual(estimate(self.floor, duplicate, [0, 0], 0).support, 100)
        self.assertFalse(estimate(self.floor, self.floor, [9, 9], 0).reliable)

    def test_no_surface(self):
        self.assertFalse(len(patches(self.floor[:11])))
        self.assertFalse(len(patches(self.floor[:, [2, 0, 1]])))
        self.assertFalse(len(patches(np.ones((50, 3)))))
        self.assertFalse(estimate(self.floor[:0], self.floor, [0, 0], 0).reliable)
        with self.assertRaises(ValueError):
            patches(np.full((30, 3), np.nan))
        with self.assertRaises(ValueError):
            estimate(self.floor, self.floor, [0, 0], np.inf)

    def test_invalid_neighbors_or_censored_heights(self):
        with self.assertRaises(ValueError):
            patches(self.floor, 1)
        invalid = self.floor.copy()
        invalid[0, 2] = np.nan
        with self.assertRaises(ValueError):
            estimate(self.floor, invalid, [0, 0], 0)

    def test_history_excludes_failed_peer_without_disabling_xy(self):
        t = np.arange(100.0)
        for dx in (0.0, 0.2):
            loops = [{"start": i, "end": i + 70, "transform": [dx, 0, 0.2, 0]} for i in (1, 3, 5, 7)]
            events = list(stream(t, np.zeros((100, 4)), loops))
            weights = np.tile(np.eye(4), (4, 1, 1))
            masks, _, old, new = selections(events, weights, np.array([False, True, False, True]))
            self.assertEqual(old.tolist(), [-1, 71, 73, 75])
            self.assertEqual(new.tolist(), [-1, -1, -1, 73])
            self.assertEqual(masks["verified"].tolist(), [False, bool(dx), bool(dx), True])
            self.assertTrue(masks["current"][1])
            prefix = selections(events[:2], weights[:2], np.array([False, True]))[0]
            for key in masks:
                np.testing.assert_array_equal(prefix[key], masks[key][:2])

    def test_corrupt_votes(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "test.csv"
            for line in ("recorded,3,40,0,50,40,2", "recorded,1,40,nan,50,40,2", "recorded,1,40,0,10,30,5"):
                p.write_text("case,i,j,height,pairs,support,runner\n" + line + "\n")
                with self.assertRaises(ValueError):
                    read_votes(p, [{"start": 1, "end": 40}])


class RecordedTests(unittest.TestCase):
    def test_three_reconstructed_votes(self):
        _, data, _ = measurements(HOLDOUT)
        tilt = Rotation.from_quat(data["tilt"])
        with np.load(ARCHIVE / "examples.npz") as f:
            for i, j in EXAMPLES:
                a, b = [patches(tilt[k].apply(f[f"reserve{k}"])) for k in (i, j)]
                pose = relative(data["odom"][i], data["odom"][j])
                v = estimate(a, b, pose[:2], pose[3])
                record = next(r for r in rows(ARCHIVE / "diagnosis.csv") if int(r["j"]) == j)
                self.assertAlmostEqual(v.height, float(record["vote_z"]), places=7)
                self.assertEqual(v.support, int(record["support"]))
                self.assertFalse(v.accepts(float(record["icp_z"])))

    def test_controls_and_decision(self):
        scores = rows(ARCHIVE / "scores.csv")
        events = rows(ARCHIVE / "events.csv")
        self.assertEqual(len(scores), len(ALL_FLIGHTS) * len(CASES) * len(POLICIES))
        self.assertEqual(verdict(scores, events), json.loads((ARCHIVE / "decision.json").read_text()))
        old = {(r["name"], r["case"], r["policy"]): r for r in rows(PREVIOUS / "scores.csv")}
        controls = [r for r in scores if r["name"] in VIRAL and r["policy"] in ("pair", "pair_full", "full")]
        self.assertEqual(len(controls), 81)
        for r in controls:
            prev = old[r["name"], r["case"], r["policy"]]
            for key in ("inserted", "extra", "scored", "first_s"):
                self.assertEqual(prev[key], r[key])
            for key in ("rmse_m", "p95_m"):
                self.assertAlmostEqual(float(prev[key]), float(r[key]), places=7)
        with self.assertRaises(ValueError):
            verdict(scores[:-1], events)
        with self.assertRaises(ValueError):
            verdict(scores, [])
        for r in scores:
            if (r["name"], r["case"], r["policy"]) == (VALIDATION, "vertical", "verified"):
                r["extra"] = "0"
        self.assertFalse(verdict(scores, events)["passed"])
        self.assertTrue(verdict(scores, events)["flights"][VALIDATION]["vertical_inconclusive"])

    def test_native_replay(self):
        table = {(r["name"], r["case"], r["policy"]): r for r in rows(ARCHIVE / "scores.csv")}
        with ThreadPoolExecutor(2) as pool:
            for name in ALL_FLIGHTS:
                track, data, w = (
                    measurements(name, ARCHIVE / "geometry", ARCHIVE)
                    if name == VALIDATION
                    else measurements(name)
                )
                loops = [r for r in data["loops"] if r["end"] + DELAY < len(data["stamps"])]
                votes = read_votes(ARCHIVE / f"{name}-votes.csv", loops)
                for case in ("recorded", "vertical"):
                    stats, log, _ = replay(name, case, track, data, loops, w[: len(loops)], votes[case], pool)
                    for r in stats:
                        prev = table[name, case, r["policy"]]
                        self.assertAlmostEqual(r["rmse_m"], float(prev["rmse_m"]), places=6)
                        self.assertEqual(r["inserted"], int(prev["inserted"]))
                    if name == HOLDOUT and case == "recorded":
                        self.assertEqual([r["j"] for r in log if r["z_peer"] >= 0], [219, 221])
                        self.assertFalse(any(r["inserted"] for r in log))
