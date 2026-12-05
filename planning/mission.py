"""Online mapping and replanning for the simulated warehouse inspection."""
import asyncio
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from mavsdk.offboard import VelocityNedYaw

from planning.voxel import Occupancy, plan

BODY_RADIUS = 0.40
CLEARANCE_MARGIN = 0.04
MAX_SPEED = 0.38
REPLAN_SECONDS = 0.4


class WarehousePlanner:
    def __init__(self, output):
        self.map = Occupancy([-3.075, -4.575, -0.075], (109, 73, 26), 0.15)
        self.radius = BODY_RADIUS + CLEARANCE_MARGIN
        self.output = Path(output)
        self.last_scan = 0
        self.updated_at = -float("inf")
        self.field = None
        self.field_version = -1

    def start_mapping(self):
        self.map.evidence.fill(0)
        self.map.updates += 1
        self.updated_at = -float("inf")

    def observe(self, stamp, cloud, position, attitude):
        if stamp - self.last_scan < 300_000_000:
            return
        rotation = Rotation.from_quat([attitude.x, attitude.y, attitude.z, attitude.w])
        # The lidar is 12 cm above the IMU with aligned axes.
        sensor = np.array(position) + rotation.apply([0, 0, 0.12])
        self.map.integrate(sensor, sensor + rotation.apply(cloud[::3]))
        self.last_scan = stamp
        self.updated_at = time.monotonic()

    def save_map(self):
        field = self.map.snapshot()
        np.savez_compressed(self.output / "voxel-map.npz", origin=self.map.origin,
                            resolution=self.map.resolution, evidence=self.map.evidence, esdf=field.esdf)

    async def reach(self, drone, feedback, goal, log):
        goal = np.asarray(goal)
        target = None
        end = time.monotonic() + 180
        replan = 0
        last_position = None
        hold_position = None
        altitude_bias = 0.0
        previous_update = time.monotonic()
        progress_at = time.monotonic()
        while time.monotonic() < end:
            position = np.asarray(feedback.position())
            now = time.monotonic()
            if np.linalg.norm(goal - position) < 0.035:
                await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                return
            if last_position is None or np.linalg.norm(position - last_position) > 0.12:
                last_position, progress_at = position, now
            if now - progress_at > 18:
                break
            record = None
            if now >= replan:
                hold_position = position if hold_position is None else hold_position
                start = time.monotonic()
                if self.field_version != self.map.updates:
                    self.field = self.map.snapshot()
                    self.field_version = self.map.updates
                result = None
                if now - self.updated_at < 1.5:
                    result = plan(self.field, position, goal, self.radius, height_limits=(1.35, 1.65))
                target = result.target if result else hold_position
                if result:
                    hold_position = None
                record = dict(map_updates=self.map.updates, scan_stamp_ns=self.last_scan,
                              start_enu=position.tolist(), goal_enu=goal.tolist(),
                              target_enu=target.tolist(),
                              elapsed_ms=1000 * (time.monotonic() - start),
                              status="goal" if result and result.reaches_goal else "partial" if result else "hold",
                              expanded=result.expanded if result else 0)
                if result:
                    record["path_enu"] = [point.tolist() for point in result.path]
                replan = time.monotonic() + REPLAN_SECONDS
            delta = target - position
            gain = min(1.5, MAX_SPEED / max(np.linalg.norm(delta[:2]), 1e-6))
            east, north = gain * delta[:2]
            dt = min(now - previous_update, 0.2)
            previous_update = now
            # PX4's simulated vertical velocity can have bias. Maintain a
            # bounded outer-loop altitude correction independent of x/y error.
            altitude_bias = float(np.clip(altitude_bias + 0.4 * delta[2] * dt, -0.30, 0.30))
            up = float(np.clip(1.4 * delta[2] + altitude_bias, -0.55, 0.55))
            await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, -up, 0))
            if record:
                record["setpoint_ned_m_s"] = [north, east, -up]
                log.write(json.dumps(record, separators=(",", ":")) + "\n")
                log.flush()
            await asyncio.sleep(0.05)
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        raise RuntimeError(f"Planner could not reach {goal.tolist()} from {position.tolist()}")
