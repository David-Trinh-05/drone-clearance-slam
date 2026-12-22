"""Check sweep geometry, real timed examples and the complete graph comparison."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS
from slam.cross_front import AXES
from slam.deskew import ARCHIVE, VARIANTS, Motion, representatives
from slam.deskew_front import pair, setup
from slam.deskew_study import configurations, prism_distance, study
from slam.robust_report import rows


def trajectory(times, translations, angles):
    quats = Rotation.from_euler("z", angles, degrees=True).as_quat()
    return Motion(np.c_[times, translations, quats])


class SweepTests(unittest.TestCase):
    def test_moving_body_and_unsorted_unsigned_times(self):
        # A world point seen from four poses must land at its scan-end coordinates.
        t = np.array([1, 0, 0.5, 0.5])
        poses = trajectory([0, 0.125], [[0, 0, 0], [1, 0, 0]], [0, 90])
        world = np.array([[4, 1, 0], [3, 5, 2], [1, 3, 0], [7, 2, 4.0]])
        body = Rotation.from_euler("z", 90 * t, degrees=True).inv().apply(world - t[:, None] * [1, 0, 0])
        scans, d = poses.compensate(body, (t * 125e6).astype("u4"), 125000000, 0.125)
        ids = representatives(body)
        self.assertEqual(len(ids), 4)
        target = np.column_stack([world[:, 1], 1 - world[:, 0], world[:, 2]])
        np.testing.assert_allclose(scans["both"], target[ids], atol=1e-6)
        np.testing.assert_allclose(
            scans["translation"] + scans["rotation"] - scans["raw"], scans["both"], atol=1e-6
        )
        self.assertAlmostEqual(d["turn_dps"], 720)
        self.assertAlmostEqual(d["speed_mps"], 8)

    def test_stationary_and_first_voxel_member(self):
        motion = trajectory([0, 0.25], np.zeros((2, 3)), [32, 32])
        points = np.array([[2.1, 0.1, 1], [2.2, 0.1, 1], [4, 0.1, 0.1]])
        clouds, d = motion.compensate(points, np.array([0, 2000, 1200]), 250000000, 0.25)
        self.assertEqual(d["covered"], 1)
        for mode in VARIANTS:
            np.testing.assert_allclose(clouds[mode], points[[0, 2]], atol=1e-6)

    def test_internal_gap_and_extrapolation(self):
        m = trajectory([0, 0.1, 0.45, 0.5], np.zeros((4, 3)), [0, 10, 30, 40])
        for end, ns in [(0.5, 450000000), (0.05, 100000000), (0.6, 120000000)]:
            clouds, stats = m.compensate(np.ones((2, 3)), np.array([0, ns]), ns, end)
            self.assertEqual(stats["covered"], 0)
            for cloud in clouds.values():
                np.testing.assert_array_equal(cloud, clouds["raw"])

    def test_invalid_times(self):
        with self.assertRaises(ValueError):
            trajectory([0, 0], np.zeros((2, 3)), [0, 0])
        m = trajectory([0, 0.1], np.zeros((2, 3)), [0, 30])
        for ticks in ([-1], [101], [np.nan], []):
            with self.assertRaises(ValueError):
                m.compensate(np.ones((1, 3)), np.array(ticks), 100, 0.1)

    def test_rotation_moves_offset_prism(self):
        a = Rotation.identity()
        expected = 2 * np.linalg.norm(PRISM_IN_BODY[:2])
        self.assertAlmostEqual(prism_distance([0, 0, 0, np.pi], a, a), expected)
        self.assertAlmostEqual(prism_distance([0, 0, 0, 0], a, a), 0)


class FlightTests(unittest.TestCase):
    def test_real_sweeps_to_icp(self):
        for name in FLIGHTS:
            motion = Motion(np.loadtxt(f"results/odometry/{name}.csv", delimiter=",", skiprows=1))
            with np.load(CROSS / f"{name}.npz") as track, np.load(ARCHIVE / f"{name}-example.npz") as sample:
                clouds = {mode: {"stamps": track["stamps"], "poses": track["poses"]} for mode in VARIANTS}
                i, j = sample["indices"]
                for k, ns in zip((i, j), sample["duration_ns"]):
                    points = sample[f"xyz{k}"].astype(float) + sample["lever"]
                    scans, meta = motion.compensate(points, sample[f"t{k}"], ns, track["stamps"][k])
                    self.assertEqual(meta["covered"], 1)
                    for mode in scans:
                        clouds[mode][f"scan{k}"] = scans[mode]
            setup(clouds)
            seed = next(r for r in rows(CROSS / f"{name}.csv") if int(r["j"]) == j)
            self.assertEqual(int(seed["i"]), i)
            expected = [r for r in rows(ARCHIVE / f"{name}-pairs.csv") if int(r["j"]) == j]
            actual = pair(seed)
            self.assertEqual(len(expected), len(VARIANTS))
            for a, b in zip(actual, expected, strict=True):
                self.assertEqual(a["mode"], b["mode"])
                self.assertEqual(a["fit"], 1)
                for key in (*AXES, "overlap"):
                    self.assertAlmostEqual(a[key], float(b[key]), places=6)

    def test_original_ids_and_fits(self):
        for name in FLIGHTS:
            old = rows(CROSS / f"{name}.csv")
            pairs = rows(ARCHIVE / f"{name}-pairs.csv")
            new = rows(ARCHIVE / f"{name}-search.csv")
            with self.assertRaises(ValueError):
                configurations(old, pairs[1:], new)
            configs = configurations(old, pairs, new)
            self.assertTrue(all(int(r["fit"]) for r in pairs))
            for a, b in zip(configs["raw"], [r for r in old if int(r["motion"])], strict=True):
                for axis in AXES:
                    self.assertAlmostEqual(float(a[axis]), float(b[axis]), places=8)

    def test_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            study(ARCHIVE, out)
            for file in ("stages.csv", "displacement.csv", "eee_02-errors.csv", "eee_03-errors.csv"):
                self.assertEqual((out / file).read_text(), (ARCHIVE / file).read_text())
            measured = rows(out / "trajectories.csv")
            self.assertEqual(len(measured), 28)
            for a, b in zip(measured, rows(ARCHIVE / "trajectories.csv"), strict=True):
                for key in ("rmse_m", "p95_m"):
                    self.assertAlmostEqual(float(a.pop(key)), float(b.pop(key)), places=5)
                self.assertEqual(a, b)
            decision = json.loads((out / "decision.json").read_text())
            self.assertTrue(decision["consistent_improvement"])
            for name in FLIGHTS:
                self.assertFalse(decision["flights"][name]["beats_odometry"])
