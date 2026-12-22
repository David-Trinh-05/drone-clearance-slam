"""Check release timing, false consensus, archive parity and immutable pose output."""

import json
import unittest
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from slam.activation import ActivationGate, stream
from slam.activation_emission import emit, replay, updates
from slam.activation_study import ARCHIVE, CASES, FLIGHTS, evaluate, inputs, perturb, summarize, verdict
from slam.density_study import ARCHIVE as DENSITY
from slam.robust_report import rows


def proposal(i, j, x=0.5, yaw=0):
    return {"start": i, "end": j, "transform": [x, 0, 0, np.deg2rad(yaw)]}


def simulate(seq, n=65):
    return list(stream(np.arange(n, dtype=float), np.zeros((n, 4)), seq))


class ActivationTests(unittest.TestCase):
    def test_isolated_and_coordinated_false_loop(self):
        # Stationary robot. Identically biased measurements fool a consistency check.
        bad = [proposal(k, 20 + k) for k in (0, 2, 4)]
        self.assertFalse(simulate(bad[:1])[0].accepted)
        out = simulate(bad)
        self.assertEqual([d.accepted for d in out], [False, False, True])
        self.assertEqual(out[-1].support, (20, 22))
        self.assertEqual(out[-1].proposal.release_s, 26)

    def test_pairwise_not_star_and_independent_endpoints(self):
        self.assertFalse(
            simulate([proposal(0, 20, 0.35), proposal(2, 22, 0.65), proposal(4, 24)])[-1].accepted
        )
        self.assertFalse(simulate([proposal(0, 20), proposal(0, 22), proposal(4, 24)])[-1].accepted)
        self.assertFalse(simulate([proposal(0, 20), proposal(1, 22), proposal(4, 24)])[-1].accepted)
        self.assertFalse(simulate([proposal(0, 20), proposal(2, 22), proposal(20, 24)])[-1].accepted)
        self.assertFalse(simulate([proposal(0, 20), proposal(2, 21), proposal(4, 24)])[-1].accepted)

    def test_inclusive_boundaries_and_expiry(self):
        seq = [proposal(0, 20, 0.25, 3), proposal(2, 23, 0.45, 5), proposal(4, 32, 0.35, 4)]
        self.assertTrue(simulate(seq)[-1].accepted)
        self.assertFalse(simulate(seq[:2] + [proposal(4, 33, 0.35, 4)])[-1].accepted)
        for x, yaw, reason in [
            (2, 0, "no_consensus"),
            (2.01, 0, "large"),
            (0.249, 0, "small"),
            (0.3, 5.1, "yaw"),
        ]:
            self.assertEqual(simulate([proposal(1, 21, x, yaw)])[0].reason, reason)

    def test_frame_rotation_and_wrapped_yaw(self):
        gate = ActivationGate()
        d = gate.push(
            0, 20, 0, 20, 22, [1, 2, 3, np.pi / 2], [1, 2.5, 3, -np.pi + 0.01], [1, 0, 0, np.pi / 2]
        )
        np.testing.assert_allclose(d.proposal.correction, [0, 0.5, 0, -0.01], atol=1e-12)

    def test_release_and_invalid_events(self):
        seq = [proposal(1, 21)]
        self.assertEqual(simulate(seq, 23), [])
        self.assertEqual(len(simulate(seq, 24)), 1)
        with self.assertRaises(ValueError):
            simulate(seq * 2)
        with self.assertRaises(ValueError):
            simulate([proposal(1, 21, np.nan)])
        with self.assertRaises(ValueError):
            list(stream([0, 0], np.zeros((2, 4)), []))

    def test_output_never_rewrites_earlier_poses(self):
        raw = np.zeros((6, 4))
        raw[:, 0] = np.arange(6)
        first, _ = emit(raw, {2: np.array([2.0, 0, 0, np.pi / 2])})
        second, jumps = emit(raw, {2: np.array([2.0, 0, 0, np.pi / 2]), 5: np.array([2.0, 4, 0, np.pi / 2])})
        np.testing.assert_array_equal(first[:5], second[:5])
        np.testing.assert_allclose(first[5, :3], [2, 3, 0], atol=1e-9)
        self.assertAlmostEqual(jumps[-1, 0], 1)


class ActivationArchive(unittest.TestCase):
    def test_stream_and_prefix_parity(self):
        history = rows(ARCHIVE / "events.csv")
        self.assertEqual(len(history), 3845)
        for name in (*FLIGHTS, "kitti00"):
            for source in ("search", "fixed") if name in FLIGHTS else ("search",):
                _, data = inputs(name, source)
                for case in CASES if name in FLIGHTS else ("recorded",):
                    poses = perturb(data, case)
                    archived = [
                        r for r in history if (r["name"], r["source"], r["case"]) == (name, source, case)
                    ]
                    events = list(stream(data["stamps"], poses, data["loops"]))
                    for r, e in zip(archived, events, strict=True):
                        self.assertEqual(
                            (int(r["i"]), int(r["j"]), int(r["release"])),
                            (e.proposal.i, e.proposal.j, e.proposal.j + 2),
                        )
                        self.assertEqual(r["reason"], e.reason)
                        self.assertEqual(
                            tuple(int(r[k]) for k in ("support_a", "support_b") if r[k]), e.support
                        )
                        self.assertAlmostEqual(float(r["norm_m"]), e.proposal.distance)
                    n = len(poses) // 2
                    part = list(stream(data["stamps"][:n], poses[:n], data["loops"]))
                    self.assertEqual(part, [e for e in events if e.proposal.j + 2 < n])

    def test_recompute_primary_against_previous_graphs(self):
        scores = rows(ARCHIVE / "scores.csv")
        self.assertEqual(len(scores), 292)
        previous = rows(DENSITY / "comparison.csv")
        summary = []

        for name in FLIGHTS:
            track, data = inputs(name, "search")
            for drift, case in enumerate(CASES[:2]):
                meta = {"name": name, "case": case, "source": "search"}
                _, out = evaluate(meta, track, data, perturb(data, case), 100, False)
                saved = [
                    r for r in scores if all(r[k] == v for k, v in meta.items()) and r["percent"] == "100"
                ]
                for a, b in zip(out, saved[:4], strict=True):
                    self.assertEqual(a["policy"], b["policy"])
                    self.assertEqual(a["inserted"], int(b["inserted"]))
                    self.assertAlmostEqual(a["rmse_m"], float(b["rmse_m"]), places=5)
                self.assertEqual(len(saved[4:]), 32)
                self.assertTrue(all(int(r["inserted"]) == out[-1]["inserted"] for r in saved[4:]))
                summary.append(summarize(meta, saved))
                prior = next(
                    r
                    for r in previous
                    if (r["name"], r["source"], r["drift"]) == (name, "search", str(drift))
                )
                for new, old in (("never", "odometry"), ("always", "all")):
                    self.assertAlmostEqual(summary[-1][new], float(prior[old]), places=6)
        self.assertEqual(verdict(summary), json.loads((ARCHIVE / "decision.json").read_text()))

    def test_emission_replay_and_prefix(self):
        track, data = inputs("eee_03", "search")
        poses = perturb(data, "unit")
        with ThreadPoolExecutor(2) as pool:
            stats, trace = replay("eee_03", "unit", "consensus", track, data, pool)
            frozen = next(
                r
                for r in rows(ARCHIVE / "emitted.csv")
                if (r["name"], r["case"], r["policy"]) == ("eee_03", "unit", "consensus")
            )
            self.assertAlmostEqual(stats["rmse_m"], float(frozen["rmse_m"]), places=5)
            n = next(r["k"] for r in trace if r["inserted"]) + 1
            prefix = {k: data[k][:n] for k in ("odom", "stamps", "tilt")}
            prefix["loops"] = data["loops"]
            shorter = updates(prefix, poses[:n], "consensus", pool)
            full = updates(data, poses, "consensus", pool)
            self.assertEqual(list(shorter), [n - 1])
            np.testing.assert_allclose(shorter[n - 1], full[n - 1], atol=1e-8)
