"""Exercise the same offboard mission loop with and without an abrupt graph update."""
from io import StringIO
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

import numpy as np

from planning.mission import WarehousePlanner
from planning.voxel import Plan


class ControlFrameTest(unittest.IsolatedAsyncioTestCase):
    async def test_global_jump_keeps_local_target_and_ned_command(self):
        async def command_with_graph(correction):
            planner = WarehousePlanner(Path("."))
            planner.loop_graph = SimpleNamespace(latest=correction)
            planner.field = object()
            planner.field_version = planner.map.updates
            planner.updated_at = float("inf")
            planner.last_scan_received_ns = 0
            planner.last_scan = 1_000_000_000
            goal = np.array([0.75, 0, 1.5])
            start = np.array([0, 0, 1.5])
            positions = iter([start, goal])
            local = SimpleNamespace(position=lambda **unused: next(positions), stamp=planner.last_scan)
            drone = SimpleNamespace(offboard=SimpleNamespace(set_velocity_ned=AsyncMock()))
            logs = StringIO()
            with patch("planning.mission.plan", return_value=Plan(goal, [start, goal], 1, True)):
                await planner.reach(drone, local, goal, logs)
            sent = [vars(call.args[0]) for call in drone.offboard.set_velocity_ned.await_args_list]
            return json.loads(logs.getvalue()), sent

        raw, raw_commands = await command_with_graph((0, np.zeros(4)))
        corrected, corrected_commands = await command_with_graph((7, np.array([1., -2., 0.6, 0.49])))
        self.assertNotEqual(raw["map_from_odom"], corrected["map_from_odom"])
        self.assertEqual(raw["target_enu"], corrected["target_enu"])
        self.assertEqual(raw_commands, corrected_commands)
        self.assertEqual(raw["setpoint_ned_m_s"], [0., 0.38, 0.])

    async def test_stale_pose_sends_zero_then_replans_after_recovery(self):
        planner = WarehousePlanner(Path("."))
        goal = np.array([0.75, 0, 1.5])
        start = np.array([0, 0, 1.5])
        samples = iter([None, start, goal])
        local = SimpleNamespace(position=lambda **unused: next(samples), stamp=1_000_000_000)
        planner.field = object()
        planner.field_version = planner.map.updates
        planner.updated_at = float("inf")
        drone = SimpleNamespace(offboard=SimpleNamespace(set_velocity_ned=AsyncMock()))
        logs = StringIO()
        with patch("planning.mission.plan", return_value=Plan(goal, [start, goal], 1, True)):
            await planner.reach(drone, local, goal, logs)
        entries = [json.loads(line) for line in logs.getvalue().splitlines()]
        self.assertEqual([row["event"] for row in entries[:2]], ["odometry_stale", "odometry_recovered"])
        self.assertEqual(entries[-1]["target_enu"], goal.tolist())
        sent = [vars(call.args[0]) for call in drone.offboard.set_velocity_ned.await_args_list]
        self.assertTrue(all(value == 0 for value in sent[0].values()))
        self.assertGreater(sent[1]["east_m_s"], 0)


if __name__ == "__main__":
    unittest.main()
