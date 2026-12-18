"""Check the covariance independently and audit the published experiment without bags."""
import csv
from dataclasses import replace
from pathlib import Path
import unittest

import numpy as np

from slam.graph import Edge, compose
from slam.loop_stress import (AMPLITUDES, BEARINGS, LIMIT, METHODS, cases,
                              innovation, predictions, propagate)


def records(path):
    with Path(path).open() as f:
        return list(csv.DictReader(f))


class LoopStress(unittest.TestCase):
    def setUp(self):
        z = ([1., 0., .1, 3.], [1., -1., .2, .4], [.7, .25, 0., -.2])
        self.chain = [Edge(i, i+1, np.array(t), np.array([.1, .2, .03, .04]))
                      for i, t in enumerate(z)]
        self.loop = Edge(0, 3, np.zeros(4), np.full(4, .02), True)

    def test_propagation_matches_numerical_jacobian(self):
        def endpoint(changes):
            pose = np.zeros(4)
            for edge, shift in zip(self.chain, changes.reshape(-1, 4)):
                pose = compose(pose, edge.transform + edge.sigma * shift)
            return pose

        mean, cov = propagate(self.chain)
        h = 1e-5
        jac = np.column_stack([(endpoint(v*h) - endpoint(-v*h))/(2*h) for v in np.eye(12)])
        np.testing.assert_allclose(cov, jac @ jac.T, atol=1e-10)
        np.testing.assert_allclose(mean, endpoint(np.zeros(12)))

    def test_yaw_wrap_and_rejection(self):
        pose, cov = propagate(self.chain)
        loop = replace(self.loop, transform=pose + [0, 0, 0, 2*np.pi])
        self.assertAlmostEqual(innovation((pose, cov), loop), 0.)
        self.assertGreater(innovation((pose, cov), replace(loop, transform=pose + [8, 0, 0, 0])), LIMIT)

    def test_fault_is_local(self):
        edges = self.chain + [self.loop]
        grid = list(cases(edges))
        self.assertEqual(len(grid), 33)
        for target, size, _, changed in grid[1:]:
            self.assertEqual(target, 3)
            self.assertEqual(changed[:3], self.chain)
            self.assertAlmostEqual(np.linalg.norm(changed[3].transform), size)
            np.testing.assert_array_equal(changed[3].transform[2:], [0., 0.])
        np.testing.assert_array_equal(self.loop.transform, np.zeros(4))

    def test_invalid_chain(self):
        with self.assertRaises(ValueError):
            predictions(self.chain[1:] + [self.loop], 4)

    def test_archived_grid(self):
        for seq, edges in [('eee_02', ['5-21', '9-32', '32-66', '14-71']),
                           ('eee_03', ['32-73', '26-78'])]:
            rows = records(f'results/slam/stress/{seq}.csv')
            controls = records(f'results/slam/solver/{seq}.csv')
            grid = {(d, e, b, a, m) for d in ('0', '1') for m in METHODS
                    for e in edges for b in AMPLITUDES for a in BEARINGS}
            grid.update((d, 'clean', 0., 0, m) for d in ('0', '1') for m in METHODS)
            actual = {}
            metrics = ('ate_rmse_m', 'ate_p95_m', 'displacement_rmse_1s_m')
            for row in rows:
                key = (row['drift'], row['edge'], float(row['bias_m']), int(row['angle_deg']))
                method = row['method']
                grid.remove((*key, method))
                actual[(*key, method)] = tuple(float(row[k]) for k in metrics)
                self.assertTrue(all(0 < x < np.inf for x in actual[(*key, method)]))
                raw = next(r for r in controls if r['drift'] == key[0] and r['method'] == 'raw')
                for k in ('matches', 'pairs'):
                    self.assertEqual(row[k], raw[k])
                self.assertEqual(row['raw_m'], raw['ate_rmse_m'])
                if key[1] == 'clean':
                    ref = next(r for r in controls if r['drift'] == key[0] and r['method'] == 'batch'
                               and r['mode'] == 'yaw' and r['loop_sigma'] == '1'
                               and r['kernel'] == method.split('+')[-1])
                    np.testing.assert_allclose(actual[(*key, method)], [float(ref[k]) for k in metrics],
                                               atol=1e-7, rtol=0)
                rejected = method == 'gate+cauchy' and float(row['score'] or 0) > LIMIT
                self.assertEqual(int(row['removed_target']), int(rejected))
                self.assertEqual(int(row['removed']), int(rejected))
            self.assertFalse(grid)
            for r in rows:
                if r['method'] == 'gate+cauchy' and r['removed'] == '0':
                    k = (r['drift'], r['edge'], float(r['bias_m']), int(r['angle_deg']))
                    self.assertEqual(actual[(*k, 'cauchy')], actual[(*k, 'gate+cauchy')])
