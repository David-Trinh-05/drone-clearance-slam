"""Causal voting, contention for one graph slot, and replay evidence."""

import itertools
import tempfile
import unittest
from pathlib import Path

import numpy as np

from slam.early_grid import MODES, counts
from slam.early_report import ROOT, report, validate
from slam.geometric_gate import AdjacentScans
from slam.robust_report import rows, write
from slam.ros_latency import reference
from slam.temporal_gate import (
    OFFSETS,
    PENDING,
    TemporalGate,
    Vote,
    decisions,
    dispatch,
    verdict,
)
from slam.temporal_study import ARCHIVE, grid, inputs
from slam.transfer_loops import factors


class CausalVerification(unittest.TestCase):
    def test_every_vote_pattern(self):
        for flags in itertools.product([False, True], repeat=4):
            votes = [Vote(d, 1, 0.5, 0.1 if accepted else 0.6, 0.2) for d, accepted in zip(OFFSETS, flags)]
            fixed = decisions(True, votes)["motion"]
            self.assertEqual(verdict("fixed", votes), fixed)
            self.assertEqual(verdict("past", votes[:2]), all(flags[:2]))
            self.assertEqual(verdict("strict", votes[:3]), all(flags[:3]))
            early = verdict("adaptive", votes[:3])
            self.assertEqual(early is PENDING, sum(flags[:3]) == 2)
            if early is not PENDING:
                self.assertEqual(early, fixed)
        with self.assertRaises(ValueError):
            verdict("adaptive", votes)
        with self.assertRaises(ValueError):
            verdict("strict", votes[1:])

    def test_one_slot_no_drops_or_duplicates(self):
        # For every short stream, compare against the complete-window proposals.
        for stream in itertools.product(["no", "yes", "late", "veto"], repeat=5):
            pending = False
            results = []
            for k in range(1, len(stream) + 2):

                def evaluate(policy, k=k, stream=stream):
                    j = k - (2 if policy == "fixed" else 1)
                    if j >= len(stream):
                        return None
                    if policy == "adaptive" and stream[j] in {"late", "veto"}:
                        return PENDING
                    return (j, k) if stream[j] in {"yes", "late"} else None

                item, pending = dispatch("adaptive", pending, evaluate)
                if item:
                    results.append(item)
            self.assertEqual(
                [j for j, _ in results], [i for i, v in enumerate(stream) if v in {"yes", "late"}]
            )
            self.assertTrue(all(k - j in (1, 2) for j, k in results))

    def test_only_available_scans(self):
        data = inputs("kitti05")
        _, (i, j, z) = next(grid(factors(data, 0)[1]))
        with np.load(ARCHIVE / "kitti05.npz") as f:
            original = dict(f)
        full = TemporalGate(AdjacentScans(data, original))
        votes = full.check(i, j, z, j + 2)
        for delay in (0, 1):
            # Physically remove future scans. Even the poses stop at the boundary.
            end = j + delay + 1
            prefix = {name: data[name][:end] for name in ("stamps", "odom", "tilt")}
            cache = {k: v for k, v in original.items() if k.startswith("scan") and int(k[4:]) < end}
            cache.update(poses=original["poses"][:end], stamps=original["stamps"][:end])
            gate = TemporalGate(AdjacentScans(prefix, cache))
            self.assertEqual(gate.check(i, j, z, end - 1, lookahead=delay), votes[: 2 + delay])
            self.assertEqual(
                gate.adjacent.check(i, j, z, past=delay == 0), full.adjacent.check(i, j, z, past=delay == 0)
            )

    def test_grid_labels_and_decisions(self):
        records = rows(ROOT / "grid.csv")
        self.assertEqual(len(records), 351)
        self.assertTrue(all(r["fixed"] == r["adaptive"] for r in records))
        self.assertEqual(sum(int(r["deferred"]) for r in records), 8)
        for name in ("kitti00", "kitti05", "kitti07"):
            subset = [r for r in records if r["sequence"] == name]
            refs = rows(ARCHIVE / f"{name}-checks.csv")
            for r, ref in zip(subset, refs, strict=True):
                for field in ("edge", "bias_m", "angle_deg", "yaw_deg", "accurate"):
                    self.assertEqual(r[field], ref[field])
                self.assertEqual(r["fixed"], ref["motion"])
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "counts.csv"
            write(path, counts(records))
            self.assertEqual(rows(path), rows(ROOT / "counts.csv"))

    def test_reject_duplicate_and_wrong_delay(self):
        records = rows(ROOT / "adaptive-recorded.csv")
        ref = reference("recorded")
        indices = [i for i, r in enumerate(records) if r["query"]]
        for value in [records[indices[0]]["query"], str(indices[1])]:
            changed = [r.copy() for r in records]
            changed[indices[1]]["query"] = value
            with self.assertRaises(ValueError):
                validate(changed, "adaptive", "recorded", ref)

    def test_rebuild_report(self):
        tables = report(ROOT)
        self.assertEqual(len(tables["scores"]), 2 * len(MODES))
        with tempfile.TemporaryDirectory() as d:
            for table, records in tables.items():
                path = Path(d) / f"{table}.csv"
                write(path, records)
                self.assertEqual(rows(path), rows(ROOT / path.name))
