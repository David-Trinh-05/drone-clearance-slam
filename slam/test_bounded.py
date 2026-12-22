"""Test delayed insertion, the correction limit and independent rescoring."""

import json
import unittest
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.activation_study import ARCHIVE as PREVIOUS
from slam.bounded import STEP_M, STEP_RAD, bounded, pairs
from slam.bounded_study import ARCHIVE, PROFILES, chain, load, replay, verdict
from slam.cross_data import HOLDOUT, VIRAL
from slam.cross_study import position_errors
from slam.graph import compose, relative, wrap
from slam.robust_report import rows


def support(*entries, n=50):
    loops = [{"start": i, "end": j, "transform": z} for i, j, z in entries]
    return list(pairs(stream(np.arange(n, dtype=float), np.zeros((n, 4)), loops)))


class BoundedTests(unittest.TestCase):
    def test_false_matches_and_delayed_release(self):
        a = (0, 20, [0.5, 0, 0, 0])
        b = (2, 22, [0.5, 0, 0, 0])
        self.assertEqual(support(a, b, n=24), [-1])
        # Two independent but identically biased registrations can fool this gate.
        self.assertEqual(support(a, b, n=25), [-1, 20])
        self.assertEqual(support(a, (0, 22, b[2])), [-1, -1])

    def test_boundaries_and_expiry(self):
        a = (0, 20, [0.15, 0, 0, np.deg2rad(5)])
        b = (12, 32, [0.27, 0, 0, np.deg2rad(3)])
        self.assertEqual(support(a, b), [-1, 20])
        self.assertEqual(support(a, (12, 33, b[2])), [-1, -1])
        self.assertEqual(support(a, (13, 32, b[2])), [-1, -1])
        for x, z, angle in [(0.149, 0, 4), (0.271, 0, 4), (0.16, 0, 5.1), (0.15, 0, 2.9), (0.15, 0.13, 4)]:
            self.assertEqual(support(a, (2, 22, [x, 0, z, np.deg2rad(angle)])), [-1, -1])
        for z in ([0, 0, 0.5, 0], [0.2, 0, 2, 0]):
            self.assertEqual(support((0, 20, z), (2, 22, z)), [-1, -1])

    def test_convergence_and_target_reversal(self):
        odom = np.zeros((9, 4))
        target = [0.12, 0.16, 0, np.deg2rad(0.7)]
        out, _ = bounded(odom, {1: target})
        np.testing.assert_allclose(out[1, :3], [0.03, 0.04, 0])
        np.testing.assert_allclose(out[4:], np.tile(target, (5, 1)), atol=1e-14)
        revised, _ = bounded(odom, {1: target, 3: np.zeros(4)})
        np.testing.assert_array_equal(out[:3], revised[:3])
        np.testing.assert_allclose(revised[4:], 0, atol=1e-14)

    def test_shortest_yaw_and_moving_target(self):
        odom = np.zeros((8, 4))
        odom[:, 0] = np.arange(8)
        odom[:, 3] = np.deg2rad(179.5)
        goal = np.array([1, 0, 0, np.deg2rad(-179.5)])
        output, _ = bounded(odom, {1: goal})
        self.assertAlmostEqual(np.degrees(output[1, 3]), 179.75)
        np.testing.assert_allclose(output[-1], compose(goal, relative(odom[1], odom[-1])), atol=1e-12)

    def test_invalid_revision_and_noop(self):
        poses = np.zeros((5, 4))
        for bad in ({0: poses[0]}, {5: poses[0]}, {1: [0, 0, 0, np.nan]}, {1: [1]}):
            with self.assertRaises(ValueError):
                bounded(poses, bad)
        np.testing.assert_array_equal(bounded(poses, {})[0], poses)


class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scores = rows(ARCHIVE / "scores.csv")
        cls.streams = defaultdict(list)
        for r in rows(ARCHIVE / "trace.csv"):
            cls.streams[tuple(r[k] for k in ("name", "case", "gate", "mode"))].append(r)

    def test_coverage_and_decision(self):
        self.assertEqual(verdict(self.scores), json.loads((ARCHIVE / "decision.json").read_text()))
        keys = {(r["name"], r["case"], r["gate"], r["mode"]) for r in self.scores}
        self.assertEqual(len(keys), len(self.scores))
        for name in VIRAL:
            for case in PROFILES:
                self.assertEqual(sum(key[:2] == (name, case) for key in keys), 7)
        self.assertEqual(len(self.streams), len(VIRAL) * 2 * 7)
        for r in rows(PREVIOUS / "emitted.csv"):
            if r["policy"] != "single":
                [new] = [
                    s
                    for s in self.scores
                    if (s["name"], s["case"], s["gate"], s["mode"])
                    == (r["name"], r["case"], r["policy"], "immediate")
                ]
                self.assertAlmostEqual(float(new["rmse_m"]), float(r["rmse_m"]), places=7)

    def test_prefix_without_future_or_reference(self):
        # Cut a perturbed chain after the first two accepted loops. Do not rescale
        # its injection or feed any Leica sample back to the solver.
        name = "eee_03"
        _, data = load(name, ARCHIVE)
        poses = chain(data, "unit")
        stamps = data["stamps"]
        loops = data["loops"]
        events = list(stream(stamps, poses, loops))
        selected = [e.proposal.j for e, s in zip(events, pairs(events), strict=True) if s >= 0]
        stop = selected[1] + DELAY + 1
        prefix = {"odom": data["odom"][:stop], "stamps": stamps[:stop]}
        loops = [r for r in loops if r["end"] + DELAY < stop]
        mask = np.array(list(pairs(stream(stamps[:stop], poses[:stop], loops)))) >= 0
        with ThreadPoolExecutor(1) as pool:
            updates = solve_releases(prefix, poses[:stop], loops, mask, pool)
        self.assertEqual(len(updates), 2)
        output, _ = bounded(poses[:stop], updates)
        full = self.streams[name, "unit", "pair", "bounded"]
        expected = [[float(r[k]) for k in ("x", "y", "z", "yaw")] for r in full[:stop]]
        np.testing.assert_allclose(output, expected, atol=1e-5, rtol=0)

    def test_audit_emitted_poses(self):
        for name in VIRAL:
            track, data = load(name, ARCHIVE)
            for case in ("recorded", "unit"):
                poses = chain(data, case)
                records = self.streams[name, case, "pair", "bounded"]
                output = np.array([[float(r[k]) for k in ("x", "y", "z", "yaw")] for r in records])
                self.assertEqual(len(output), len(poses))
                errors = position_errors(name, output, data, track)
                logged = [float(r["error_m"]) for r in records if r["error_m"]]
                np.testing.assert_allclose(logged, errors, atol=1e-8)
                for k in range(1, len(output)):
                    delta = output[k] - compose(output[k - 1], relative(poses[k - 1], poses[k]))
                    self.assertLessEqual(np.linalg.norm(delta[:3]), STEP_M + 1e-8)
                    self.assertLessEqual(abs(wrap(delta[3])), STEP_RAD + 1e-8)
                    self.assertAlmostEqual(np.linalg.norm(delta[:3]), float(records[k]["step_m"]), places=7)

    def test_held_out_solver_replay(self):
        track, data = load(HOLDOUT, ARCHIVE)
        with ThreadPoolExecutor(2) as pool:
            scores, _ = replay(HOLDOUT, "unit", track, data, pool)
        expected = [r for r in self.scores if (r["name"], r["case"]) == (HOLDOUT, "unit")]
        for actual, ref in zip(scores, expected, strict=True):
            self.assertEqual(actual["inserted"], int(ref["inserted"]))
            self.assertAlmostEqual(actual["rmse_m"], float(ref["rmse_m"]), delta=1e-5)
