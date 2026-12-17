import json
import unittest

import numpy as np

from planning.retime import DATA, audit, route, timed
from planning.voxel import Occupancy


class TimingTest(unittest.TestCase):
    def setUp(self):
        self.wide = json.loads((DATA / "retiming.json").read_text())["routes"]["wide"]
        self.length = np.linalg.norm(np.subtract(*self.wide["points"][:2]))
        self.motion = self.wide["motions"][0]

    def test_missing_motion_and_corrupt_phase(self):
        self.wide["motions"].pop()
        with self.assertRaises(ValueError):
            timed(self.wide, saved=self.wide)
        self.motion["phases"][0][1] *= 2
        with self.assertRaises(ValueError):
            audit(self.length, self.motion)

    def test_terminal_state_and_distance(self):
        self.assertAlmostEqual(audit(self.length, self.motion), self.motion["duration"])
        with self.assertRaises(ValueError):
            audit(self.length + 0.2, self.motion)
        self.motion["phases"][-1][0] = 0.
        with self.assertRaises(ValueError):
            audit(self.length, self.motion)

    def test_rejects_partial_route_after_valid_leg(self):
        grid = Occupancy([0, 0, 0], (30, 20, 15), 0.2)
        grid.evidence.fill(-2)
        grid.evidence[18, :, :] = 8
        start, via, goal = grid.centers([[4, 8, 7], [12, 8, 7], [25, 8, 7]])
        field = grid.snapshot()
        self.assertIsNotNone(route(field, start, [via]))
        self.assertIsNone(route(field, start, [via, goal]))
        self.assertEqual(timed(None), {"status": "no_complete_route"})


if __name__ == "__main__":
    unittest.main()
