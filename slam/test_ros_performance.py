"""Performance evidence must cover the exact requests, including rejected proposals."""

import csv
import gzip
import tempfile
import unittest
from pathlib import Path

from slam.robust_report import rows, write
from slam.ros_performance import ROOT, decisions, report, summary, verify_scores

ARCHIVE = ROOT / "performance"


class ReplayCounters(unittest.TestCase):
    def test_repeatable_summary(self):
        info = report(ARCHIVE)
        self.assertEqual(sum(r["requests"] for r in info if r["path"] == "graph"), 6 * 13149)
        self.assertEqual(sum(r["requests"] for r in info if r["path"] == "scans"), 6 * 331)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "summary.csv"
            write(path, info)
            self.assertEqual(rows(path), rows(ARCHIVE / "summary.csv"))

    def test_changed_decision_or_nonfinite_time_fails(self):
        with gzip.open(ARCHIVE / "isam21.csv.gz", "rt") as f:
            trace = list(csv.DictReader(f))
        timeline = decisions()
        trace[0]["decision"] = "3"
        with self.assertRaises(ValueError):
            summary("isam21", trace, timeline)
        with gzip.open(ARCHIVE / "parallel.csv.gz", "rt") as f:
            trace = list(csv.DictReader(f))
        trace[-1]["elapsed_ms"] = "nan"
        with self.assertRaises(ValueError):
            summary("parallel", trace, timeline)

    def test_reject_score_regressions(self):
        scores = rows(ARCHIVE / "isam2.csv")
        for field, value in (
            ("rmse_m", "0.9"),
            ("p95_m", "inf"),
            ("max_step_deg", "0.251"),
            ("vertical", "99"),
        ):
            trial = [{**scores[0], field: value}, *scores[1:]]
            with self.assertRaises(ValueError):
                verify_scores(trial, False)
        with self.assertRaises(ValueError):
            verify_scores(scores[1:], False)
