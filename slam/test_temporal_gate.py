"""SE(3) conventions, temporal boundaries and reproducibility of the archived study."""

import json
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.geometric_gate import AdjacentScans
from slam.geometry_study import ARCHIVE as PREVIOUS
from slam.robust_report import rows
from slam.temporal_gate import OFFSETS, POLICIES, TemporalGate, Vote, consensus, cycle, decisions, lift
from slam.temporal_report import assess, key, report, searches
from slam.temporal_study import ARCHIVE, grid, inputs, paired_trials, verify
from slam.transfer_data import KITTI_ROUTES, KITTI_TEST
from slam.transfer_loops import factors, project
from slam.yaw_study import KERNELS


def load(name):
    with np.load(ARCHIVE / f"{name}.npz") as f:
        return TemporalGate(AdjacentScans(inputs(name), dict(f)))


def proposal(row):
    return np.array([float(row[k]) for k in ("x", "y", "z", "yaw")])


class TemporalGateTests(unittest.TestCase):
    def test_lift_and_cycle_with_nonzero_tilt(self):
        left, right = Rotation.from_euler("xy", [[0.26, 0.14], [-0.1, 0.24]])
        z = np.array([1.0, -3.0, 0.9, np.pi - 0.001])
        prediction = lift(z, left, right)
        np.testing.assert_allclose(project(prediction, left, right), z, atol=1e-12)
        delta = np.eye(4)
        delta[:3, :3] = Rotation.from_euler("x", 3, degrees=True).as_matrix()
        delta[:3, 3] = [0.12, 0.16, 0]
        np.testing.assert_allclose(cycle(prediction, prediction @ delta), [0.2, 3], atol=1e-10)
        with self.assertRaises(ValueError):
            lift([1.0, 2.0, np.nan, 0.0], left, right)

    def test_exact_thresholds_and_missing_registration(self):
        votes = [Vote(d, 4, 0.30, 0.35, 2.0) for d in OFFSETS]
        votes[0] = Vote(-2, 4, 0.29999, 0.0, 0.0)
        self.assertTrue(consensus(votes, True))
        votes[1] = Vote(-1, 4, 0.4)
        self.assertTrue(consensus(votes))
        self.assertFalse(consensus(votes, True))
        self.assertFalse(Vote(1, 4, 0.8, 0.35001, 0).consistent)
        self.assertFalse(Vote(1, 4, 0.8, 0, 2.001).consistent)
        with self.assertRaises(ValueError):
            consensus(votes[:3] + [votes[1]])
        self.assertFalse(decisions(False, votes)["both"])
        self.assertTrue(decisions(False, votes)["temporal"])

    def test_pending_and_end_of_recording(self):
        gate = load("kitti07")
        z = inputs("kitti07")["loops"][0]["transform"]
        for last in [107, 108]:
            self.assertIsNone(gate.check(2, 107, z, last))
        with self.assertRaises(ValueError):
            decisions(True, None)
        for i, j in [(0, 107), (2, 109), (2, 110), (104, 109)]:
            self.assertEqual(gate.check(i, j, z, 110), ())
        for i, j, last in [(4, 1, 110), (-1, 107, 108), (1, 100, 99), (1, 105, 111)]:
            with self.assertRaises(ValueError):
                gate.check(i, j, z, last)
        votes = gate.check(2, 107, z, 109)
        self.assertEqual(votes, gate.check(2, 107, z, 110))
        self.assertTrue(consensus(votes, True))
        self.assertTrue(all(0 <= v.anchor <= 5 for v in votes))

    def test_parallel_votes_are_ordered_and_match_serial(self):
        z = inputs("kitti07")["loops"][0]["transform"]
        expected = load("kitti07").check(2, 107, z, 109)
        with ThreadPoolExecutor(max_workers=4) as pool:
            for _ in range(3):
                gate = load("kitti07")
                self.assertIsNone(gate.check(2, 107, z, 108, pool=pool))
                self.assertEqual(gate.check(2, 107, z, 109, pool=pool), expected)

    def test_no_lookahead_beyond_deadline(self):
        gate = load("kitti05")
        edge = inputs("kitti05")["loops"][0]
        i, j, z = edge["start"], edge["end"], edge["transform"]
        # Keep only the allowed scans, poison every later pose.
        original = gate.check(i, j, z, len(gate.poses) - 1)
        restricted = load("kitti05")
        allowed = set(range(i - 3, i + 4)) | {j + offset for offset in OFFSETS}
        for k in list(restricted.adjacent.cache):
            if k.startswith("scan") and int(k[4:]) not in allowed:
                del restricted.adjacent.cache[k]
        restricted.poses[j + 3 :] = np.nan
        self.assertEqual(original, restricted.check(i, j, z, j + 2))
        self.assertEqual([v.offset for v in original], list(OFFSETS))
        self.assertTrue(all(np.isfinite(v.coverage) for v in original))

    def test_motion_can_veto_coverage(self):
        votes = [Vote(d, 5, 0.7, 0.1, 1.0) for d in OFFSETS]
        votes[2] = Vote(1, 5, 0.6, 0.36, 0)
        self.assertTrue(decisions(True, votes)["motion"])
        votes[3] = Vote(2, 5, 0.65, 0, 2.1)
        self.assertTrue(decisions(True, votes)["both"])
        self.assertFalse(decisions(True, votes)["motion"])

    def test_two_lookalike_intersections(self):
        gate = load("kitti07")
        row = next(r for r in searches(ARCHIVE, ["kitti07"]) if (r["start"], r["end"]) == ("66", "92"))
        z = proposal(row)
        saved = z.copy()
        out = verify(gate, 66, 92, z)
        np.testing.assert_array_equal(saved, z)
        self.assertGreater(float(row["error_m"]), 150)
        self.assertEqual([out[k] for k in POLICIES], [1, 1, 0, 0, 0])
        self.assertEqual(out["votes"], 2)
        for i in range(4):
            self.assertAlmostEqual(out[f"coverage_{i}"], float(row[f"coverage_{i}"]), places=5)

    def test_held_out_distant_misses(self):
        gate = load("kitti00")
        for i, j in ((12, 56), (58, 156)):
            row = next(
                r for r in searches(ARCHIVE, ["kitti00"]) if int(r["start"]) == i and int(r["end"]) == j
            )
            self.assertEqual(row["kind"], "distant")
            self.assertGreater(float(row["error_m"]), 150.0)
            out = verify(gate, i, j, proposal(row))
            self.assertEqual(out["motion"], 1)
            self.assertEqual(out["cycles"], int(row["cycles"]))

    def test_prior_search_and_solver_controls(self):
        previous = rows(PREVIOUS / "candidates.csv")
        candidates = searches(ARCHIVE, KITTI_TEST)
        self.assertEqual(len(candidates), 144)
        for old, new in zip(previous, candidates, strict=True):
            self.assertEqual(old, {k: new[k] for k in old})
        for name in KITTI_TEST:
            current = rows(ARCHIVE / f"{name}-solves.csv")
            prior = rows(PREVIOUS / f"{name}-solves.csv")
            for p, old in [("icp", "unchanged"), ("geometry", "adjacent")]:
                a = [r for r in current if r["policy"] == p]
                b = [r for r in prior if r["policy"] == old]
                self.assertEqual([{**r, "policy": old} for r in a], b)

    def test_retention_denominator(self):
        r = assess(searches(ARCHIVE, KITTI_TEST))
        self.assertEqual((r["near_kept"], r["near_accurate"]), (41, 43))
        self.assertTrue(r["retention_pass"])
        self.assertTrue(r["fewer_false_accepts"])
        empty = assess([])
        self.assertFalse(empty["retention_pass"])
        self.assertFalse(empty["fewer_false_accepts"])


class TemporalArchive(unittest.TestCase):
    def test_selected_scans_and_solver_pairing(self):
        for name in KITTI_ROUTES:
            data = inputs(name)
            gate = load(name)
            _, edges = factors(data, 0)
            checks = rows(ARCHIVE / f"{name}-checks.csv")
            for (case, job), row in zip(grid(edges), checks, strict=True):
                self.assertEqual(key(case), key(row))
                if (
                    case["bias_m"] == 0
                    and case["yaw_deg"] == 0
                    or case["bias_m"] == 2
                    and case["angle_deg"] == 225
                ):
                    result = verify(gate, *job)
                    for f in (*POLICIES, "context", "votes", "cycles"):
                        self.assertEqual(result[f], int(row[f]))
            actual = iter(rows(ARCHIVE / f"{name}-solves.csv"))
            for case, retained in paired_trials(edges, checks):
                self.assertEqual(sum(not e.loop for e in retained), len(gate.poses) - 1)
                for k in KERNELS:
                    row = next(actual)
                    self.assertEqual(row["kernel"], k)
                    self.assertEqual({f: row[f] for f in case}, {f: str(v) for f, v in case.items()})
            self.assertIsNone(next(actual, None))
            with self.assertRaises(ValueError):
                list(paired_trials(edges, checks[::-1]))

    def test_verdict_logic_and_timing(self):
        timing = rows(ARCHIVE / "timing.csv")
        for n in KITTI_ROUTES:
            checks = rows(ARCHIVE / f"{n}-checks.csv")
            by_key = {key(r): r for r in checks}
            timed = [r for r in timing if r["sequence"] == n]
            self.assertEqual(len(timed), len(inputs(n)["loops"]) * 9 * 3 * 4)
            for r in timed:
                self.assertEqual(r["kept"], by_key[key(r)][r["policy"]])
                self.assertGreater(float(r["wall_ms"]), 0.0)
            for r in checks + searches(ARCHIVE, [n]):
                if not int(r["icp"]):
                    self.assertEqual((r["accurate"], r["motion"]), ("", ""))
                    continue
                self.assertEqual(
                    int(r["accurate"]), int(float(r["error_m"]) <= 0.50 and float(r["error_deg"]) <= 3)
                )
                if int(r["context"]):
                    votes = [
                        Vote(
                            d,
                            int(r[f"anchor_{i}"]),
                            float(r[f"coverage_{i}"]),
                            float(r[f"shift_m_{i}"]) if r[f"shift_m_{i}"] else None,
                            float(r[f"rotation_deg_{i}"]) if r[f"rotation_deg_{i}"] else None,
                        )
                        for i, d in enumerate(OFFSETS)
                    ]
                    self.assertEqual(sum(v.supports for v in votes), int(r["votes"]))
                    self.assertEqual(sum(v.consistent for v in votes), int(r["cycles"]))
                self.assertLessEqual(int(r["cycles"]), int(r["votes"]))
                self.assertEqual(int(r["temporal"]), int(r["votes"]) >= 3)
                self.assertEqual(int(r["both"]), int(r["geometry"]) and int(r["temporal"]))
                self.assertEqual(int(r["motion"]), int(r["both"]) and int(r["cycles"]) >= 3)

    def test_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for p in ARCHIVE.glob("kitti*.csv"):
                (folder / p.name).write_bytes(p.read_bytes())
            outcome = report(folder)
            self.assertEqual(outcome, json.loads((ARCHIVE / "decision.json").read_text()))
            for name in ("summary.csv", "confusion.csv"):
                self.assertEqual(rows(folder / name), rows(ARCHIVE / name))
