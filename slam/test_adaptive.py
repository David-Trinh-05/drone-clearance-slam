"""Regression tests for dispersion, vertical-only corrections and the published verdict."""

import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from slam.adaptive import adjusted, assess
from slam.adaptive_audit import FAILURES, controls, elapsed, verdict
from slam.adaptive_front import ARCHIVE
from slam.adaptive_study import CASES, POLICIES, decisions, inputs, replay
from slam.cross_data import ADAPTIVE_TEST, EVALUATION, HOLDOUT
from slam.graph import relative
from slam.height_check import Vote, estimate, patches, sector_spread
from slam.height_front import ARCHIVE as HEIGHT
from slam.height_front import EXAMPLES
from slam.robust_report import rows


class DispersionTests(unittest.TestCase):
    def test_sector_replicas_and_degenerate_support(self):
        xy = np.array([[1, 0], [0, 1], [-1, 0], [0, -1]])
        h = np.arange(4.0)
        # Omit one quadrant => medians 2,2,1,1.
        spread, k = sector_spread(h, xy)
        self.assertEqual(k, 4)
        self.assertAlmostEqual(spread, np.sqrt(0.75))
        self.assertEqual(sector_spread(h, xy * 0 + 1), (0.0, 1))
        self.assertEqual(sector_spread(h * 0, xy), (0.0, 4))

    def test_height_identity_and_stability(self):
        rng = np.random.default_rng(43)
        a = rng.uniform(-3, 3, size=(400, 3))
        b = a.copy()
        b[:, 2] -= 0.19
        clean = estimate(a, b, [0, 0], 0, dispersion=True)
        old = estimate(a, b, [0, 0], 0)
        self.assertEqual(old, replace(clean, sectors=0, mad=0, jackknife=0))
        self.assertEqual(clean.sectors, 8)
        b[:, 2] += np.sign(a[:, 0]) * 0.02
        noisy = estimate(a, b, [0, 0], 0, dispersion=True)
        self.assertGreater(noisy.mad + noisy.jackknife, 0)
        self.assertGreater(assess(noisy, 0.19, 0.8).scale, assess(clean, 0.19, 0.8).scale)

    def test_empty_ambiguous_and_invalid(self):
        for v in (Vote(None, 0, 0, 0), Vote(0.1, 50, 29, 4), Vote(0.1, 80, 40, 36)):
            self.assertFalse(assess(v, 0.1, 1).accepted)
        for w in (0, -1, np.inf, np.nan):
            with self.assertRaises(ValueError):
                assess(Vote(None, 0, 0, 0), 0.1, w)
        for v in (Vote(0.1, 50, 40, 2), Vote(0.1, 50, 40, 2, np.nan, 0, 3), Vote(0.1, 50, 40, 2, 0, -1, 4)):
            with self.assertRaises(ValueError):
                assess(v, 0.1, 0.5)

    def test_adaptive_limit_and_mixture(self):
        v = Vote(0.0, 200, 160, 8, 0.002, 0.001, 8)
        c = assess(v, 0.1, 1.0)
        self.assertGreater(c.scale, 0.02)
        self.assertLess(c.threshold, 0.13)
        self.assertTrue(assess(v, c.threshold, 1.0).accepted)
        self.assertFalse(assess(v, c.threshold + 1e-6, 1.0).accepted)
        noisy = replace(v, mad=0.04, jackknife=0.02, sectors=2)
        d = assess(noisy, 0.13, 0.9)
        self.assertTrue(d.accepted)
        self.assertFalse(assess(noisy, 0.130001, 0.9).accepted)
        self.assertLess(d.share, c.share)
        self.assertLess(d.gain, 1.0)
        self.assertAlmostEqual(d.mean, 0.13 * (1 - d.share))
        variance = 0.05**2 / 0.9
        self.assertAlmostEqual(
            variance / d.gain,
            d.share * (d.scale**2 + d.mean**2) + (1 - d.share) * (variance + (0.13 - d.mean) ** 2),
        )

    def test_cross_terms_preserved_and_inputs_immutable(self):
        v = Vote(0.0, 90, 60, 30, 0.04, 0.02, 2)
        w = np.array([np.eye(4) * 0.8, np.eye(4)])
        w[0, 0, 2] = w[0, 2, 0] = 0.35
        loops = [{"transform": [2.0, 1.0, 0.125, 0.2]}] * 2
        c = assess(v, 0.125, 0.8)
        self.assertLess(c.gain, 1.0)
        for blend, scale in [(True, False), (False, True), (True, True)]:
            updated, weights = adjusted(loops, w, [c, c], [True, False], blend=blend, scale=scale)
            self.assertAlmostEqual(updated[0]["transform"][2], c.mean if blend else 0.125)
            self.assertEqual(updated[1], loops[1])
            gain = c.gain if scale else 1.0
            self.assertAlmostEqual(weights[0, 0, 2], 0.35 * np.sqrt(gain))
            self.assertAlmostEqual(weights[0, 2, 2], 0.8 * gain)
            np.testing.assert_allclose(weights[0], weights[0].T)
            self.assertGreater(np.linalg.eigvalsh(weights[0]).min(), 0)
            np.testing.assert_array_equal(weights[1], w[1])
        self.assertEqual(loops[0]["transform"][2], 0.125)
        self.assertEqual(w[0, 2, 2], 0.8)

    def test_decisions_are_prefix_only(self):
        t = np.arange(100.0)
        for dx in (0.0, 0.17):
            loops = [{"start": i, "end": 70 + i, "transform": [dx, 0, 0.2, 0]} for i in (1, 3, 5)]
            w = np.tile(np.eye(4), (3, 1, 1))
            votes = [
                Vote(None, 0, 0, 0),
                Vote(0.21, 80, 70, 3, 0.02, 0.004, 4),
                Vote(1.0, 80, 70, 3, 0.02, 0.004, 4),
            ]
            poses = np.zeros((len(t), 4))
            result = decisions(poses, t, loops, w, votes)
            prefix = decisions(poses[:76], t[:76], loops[:2], w[:2], votes[:2])
            for key in POLICIES:
                np.testing.assert_array_equal(result[0][key][:2], prefix[0][key])
            self.assertEqual(result[1].tolist(), [False, not dx, False])
            self.assertEqual(result[0]["adaptive"].tolist(), [False, True, bool(dx)])
            self.assertEqual(result[0]["verified"][1], bool(dx))


class RecordedTests(unittest.TestCase):
    def test_saved_dispersion(self):
        _, data, loops, _, votes = inputs(HOLDOUT, ARCHIVE)
        tilt = Rotation.from_quat(data["tilt"])
        with np.load(HEIGHT / "examples.npz") as examples:
            for i, j in EXAMPLES:
                a, b = [patches(tilt[k].apply(examples[f"reserve{k}"])) for k in (i, j)]
                pose = relative(data["odom"][i], data["odom"][j])
                v = estimate(a, b, pose[:2], pose[3], dispersion=True)
                k = next(k for k, r in enumerate(loops) if r["end"] == j)
                expected = votes["recorded"][k]
                self.assertEqual(v.sectors, expected.sectors)
                np.testing.assert_allclose(
                    [v.height, v.mad, v.jackknife],
                    [expected.height, expected.mad, expected.jackknife],
                    atol=1e-8,
                )

    def test_decision_and_controls(self):
        scores = rows(ARCHIVE / "scores.csv")
        events = rows(ARCHIVE / "events.csv")
        self.assertEqual(controls(scores), 144)
        decision, audit = verdict(scores, events)
        self.assertEqual(decision, json.loads((ARCHIVE / "decision.json").read_text()))
        self.assertEqual(len(audit), len(CASES) * len(EVALUATION))
        with self.assertRaises(ValueError):
            verdict(scores[:-1], events)
        with self.assertRaises(ValueError):
            verdict(scores, events + [events[-1]])
        self.assertEqual(elapsed({"first_z_s": "", "duration_s": "30"}), 30)
        for r in scores:
            if (r["name"], r["case"], r["policy"]) == (ADAPTIVE_TEST, "recorded", "adaptive"):
                r["rmse_m"] = "10"
        self.assertFalse(verdict(scores, events)[0]["held_out_passed"])

    def test_native_graph(self):
        scores = {(r["name"], r["case"], r["policy"]): r for r in rows(ARCHIVE / "scores.csv")}
        with ThreadPoolExecutor(2) as pool:
            for name in EVALUATION:
                track, data, loops, w, votes = inputs(name, ARCHIVE)
                for case in ("recorded", "vertical"):
                    stats, events, _ = replay(name, case, track, data, loops, w, votes[case], pool)
                    for r in stats:
                        expected = scores[name, case, r["policy"]]
                        self.assertAlmostEqual(r["rmse_m"], float(expected["rmse_m"]), places=6)
                        self.assertEqual(r["extra"], int(expected["extra"]))
                    if name in FAILURES and case == "recorded":
                        failed = [r for r in events if (r["i"], r["j"]) in FAILURES[name]]
                        self.assertEqual(len(failed), len(FAILURES[name]))
                        self.assertFalse(any(r["inserted"] for r in failed))
