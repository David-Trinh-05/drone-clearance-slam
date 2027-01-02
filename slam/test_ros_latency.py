"""Clock arithmetic, replay integrity and decision-age accounting."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from slam.robust_report import rows, write
from slam.ros_latency import ROOT, RUNS, load, measurements, summary
from slam.ros_pacing import schedule, wait_until


class ReplayClock(unittest.TestCase):
    def test_irregular_intervals(self):
        stamps = [1100, 1100.25, 1101.5, 1104]
        np.testing.assert_array_equal(schedule(stamps, 4), [0, 62500000, 375000000, 1000000000])

    def test_invalid_rate_and_timestamps(self):
        for rate in [np.nan, np.inf, 0, -1, 1e-20, 1e20]:
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                schedule([0, 2], rate)
        for stamps in [[], [2, 1], [2, 2], [0, np.nan], [np.inf], [[3, 4]]]:
            with self.subTest(stamps=stamps), self.assertRaises(ValueError):
                schedule(stamps, 1)

    def test_early_wakeup_and_overdue_frame(self):
        pauses = []
        clock = iter([0, 800000000, 1000000004, 2000000000])
        self.assertEqual(wait_until(1000000000, clock.__next__, pauses.append), 1000000004)
        self.assertEqual(wait_until(1100000000, clock.__next__, pauses.append), 2000000000)
        self.assertEqual(pauses, [1.0, 0.2])


class ReplayAudit(unittest.TestCase):
    def setUp(self):
        # Frame 0 meets its next release exactly. Frame 1 blocks two later arrivals.
        self.stamps = [0, 1, 2, 3]
        self.expected = []
        self.trace = []
        for k, (start, end) in enumerate([(0, 1000), (1000, 3100), (3101, 3201), (3201, 3301)]):
            ref = {"k": str(k), "decision": "3" if k == 3 else "0", "query": "1" if k == 3 else ""}
            self.expected.append(ref)
            self.trace.append(
                dict(
                    ref,
                    rate=1,
                    due_ns=k * 10**9,
                    begin_ns=start * 10**6,
                    send_ns=(start + 10) * 10**6,
                    end_ns=end * 10**6,
                )
            )

    def measure(self):
        return measurements(self.trace, self.stamps, 1, self.expected)

    def test_exact_deadline_and_backlog(self):
        m = self.measure()
        np.testing.assert_array_equal(m["backlog"], [0, 2, 1, 0])
        np.testing.assert_array_equal(m["late_ms"], [0, 0, 1101, 201])
        self.assertEqual(m["window_ms"][0], 2000)
        self.assertEqual(m["age_ms"][0], 2000 + 201 + 10 + 90)
        self.assertEqual(summary("z", m)["overruns"], 2)
        self.assertAlmostEqual(summary("z", m)["median_window_pct"], 100 * 2000 / 2301)

    def test_reject_reordered_or_corrupt_data(self):
        for field, value in [
            ("decision", "2"),
            ("query", "0"),
            ("k", "2"),
            ("rate", "nan"),
            ("begin_ns", 3100000000),
            ("send_ns", 3200000000),
            ("end_ns", 3211000000),
            ("due_ns", 0),
        ]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                measurements(
                    [*self.trace[:-1], dict(self.trace[-1], **{field: value})], self.stamps, 1, self.expected
                )
        self.trace.pop()
        with self.assertRaises(ValueError):
            self.measure()

    def test_archived_runs(self):
        report = []
        for name in RUNS:
            m = load(ROOT, name)
            info = summary(name, m)
            self.assertEqual((info["frames"], info["proposals"]), (331, 205))
            self.assertEqual(info["insertions"], 12 if name == "z" else 0)
            np.testing.assert_allclose(m["age_ms"], m["window_ms"] + m["response_ms"][m["candidate"]])
            np.testing.assert_allclose(m["response_ms"], m["late_ms"] + m["prepare_ms"] + m["service_ms"])
            report.append(info)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "summary.csv"
            write(path, report)
            self.assertEqual(rows(path), rows(ROOT / "summary.csv"))
