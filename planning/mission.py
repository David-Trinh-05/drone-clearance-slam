"""Online mapping and replanning for the simulated warehouse inspection."""
import asyncio
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from mavsdk.offboard import VelocityNedYaw

from planning.clearance import MISSION_CLEARANCE, VoxelSurface, correction, measure, sweep
from planning.voxel import Occupancy, plan

BODY_RADIUS = 0.40
CLEARANCE_MARGIN = 0.04
MAX_SPEED = 0.38
REPLAN_SECONDS = 0.4


class WarehousePlanner:
    def __init__(self, output, calibration_path=None):
        self.map = Occupancy([-3.075, -4.575, -0.075], (109, 73, 26), 0.15)
        self.calibration = None
        if calibration_path:
            self.calibration = json.loads(calibration_path.read_text())
            if (self.calibration["voxel_resolution_m"] != self.map.resolution
                    or self.calibration["mission_clearance_m"] != MISSION_CLEARANCE):
                raise ValueError("Calibration range and clearance threshold must match the planner")
        self.radius = 0.256 if self.calibration else BODY_RADIUS + CLEARANCE_MARGIN
        self.output = Path(output)
        self.last_scan = 0
        self.updated_at = -float("inf")
        self.field = None
        self.field_version = -1
        self.last_scan_received_ns = None
        self.loop_graph = None
        self.last_integrate_ms = None

    def start_mapping(self):
        if self.loop_graph:
            self.loop_graph.start()
        self.map.evidence.fill(0)
        self.map.last_hit_ns.fill(0)
        self.map.updates += 1
        self.updated_at = -float("inf")
        self.last_scan_received_ns = None

    def observe(self, stamp, cloud, position, attitude, received_ns):
        if stamp - self.last_scan < 300_000_000:
            return
        start = time.monotonic_ns()
        rotation = Rotation.from_quat([attitude.x, attitude.y, attitude.z, attitude.w])
        # The lidar is 12 cm above the IMU with aligned axes.
        sensor = np.array(position) + rotation.apply([0, 0, 0.12])
        self.map.integrate(sensor, sensor + rotation.apply(cloud[::3]), stamp)
        self.last_scan = stamp
        self.updated_at = time.monotonic()
        self.last_scan_received_ns = received_ns
        self.last_integrate_ms = (time.monotonic_ns() - start) / 1e6
        if self.loop_graph:
            self.loop_graph.observe(stamp, cloud, position, attitude)

    def save_map(self):
        field = self.map.snapshot()
        np.savez_compressed(self.output / "voxel-map.npz", origin=self.map.origin,
                            resolution=self.map.resolution, evidence=self.map.evidence, esdf=field.esdf,
                            last_hit_ns=self.map.last_hit_ns)

    def verify_target(self, result, position, attitude, stamp):
        """Try shorter checked prefixes when the full lookahead fails the body test."""
        surface = VoxelSurface(None, self.map.resolution, tree=self.field.obstacles,
                               hit_stamps=self.map.last_hit_ns[self.field.occupied],
                               current_stamp=stamp)
        target_attitude = Rotation.from_euler("z", np.pi / 2).as_quat()
        start_attitude = [attitude.x, attitude.y, attitude.z, attitude.w]
        diagnostic = None
        for target in reversed(result.path[1:]):
            if not 1e-6 < np.linalg.norm(target - position) <= 1.0:
                continue
            if not self.field.segment_is_clear(position, target, self.radius):
                continue
            body, padding = sweep([position, target], [start_attitude, target_attitude])
            grid_indices = self.map.indices(body.reshape(-1, 3))
            inside = ((grid_indices >= 0) & (grid_indices < self.map.shape)).all()
            if not inside:
                continue
            observed_fraction = float(np.mean(self.field.free[tuple(grid_indices.T)]))
            score = measure(surface, body, padding)
            age = score.age_s if score.age_s is not None else float("inf")
            margin = correction(self.calibration, score.support, age)
            passed = np.isfinite(score.lower) and score.lower - margin >= MISSION_CLEARANCE
            diagnostic = dict(sampled_clearance_m=score.lower if np.isfinite(score.lower) else None,
                              margin_m=margin, surface_support=score.support, surface_age_s=score.age_s,
                              observed_body_center_fraction=observed_fraction,
                              accepted=bool(passed), checked_target_enu=target.tolist())
            if passed:
                result.target = target
                return result, diagnostic
        return None, diagnostic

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
        stale_since = None
        while time.monotonic() < end:
            sample = feedback.position(allow_stale=True)
            now = time.monotonic()
            if sample is None:
                await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                if stale_since is None:
                    stale_since = now
                    log.write(json.dumps(dict(event="odometry_stale", stamp_ns=feedback.stamp)) + "\n")
                    log.flush()
                if now - stale_since >= 3.0:
                    raise RuntimeError("FAST-LIO odometry unavailable after bounded hold")
                await asyncio.sleep(0.05)
                continue
            if stale_since is not None:
                log.write(json.dumps(dict(event="odometry_recovered", stamp_ns=feedback.stamp,
                                          hold_wall_s=now-stale_since)) + "\n")
                log.flush()
                stale_since = None
                progress_at = now
                hold_position = None
                replan = 0
            position = np.asarray(sample)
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
                result, body_check = None, None
                if now - self.updated_at < 1.5:
                    result = plan(self.field, position, goal, self.radius, height_limits=(1.35, 1.65))
                if self.calibration and result:
                    result, body_check = self.verify_target(result, position, feedback.attitude, feedback.stamp)
                target = result.target if result else hold_position
                if result:
                    hold_position = None
                record = dict(map_updates=self.map.updates, scan_stamp_ns=self.last_scan,
                              pose_stamp_ns=feedback.stamp,
                              start_enu=position.tolist(), goal_enu=goal.tolist(),
                              target_enu=target.tolist(),
                              elapsed_ms=1000 * (time.monotonic() - start),
                              status="goal" if result and result.reaches_goal else "partial" if result else "hold",
                              expanded=result.expanded if result else 0,
                              map_integration_ms=self.last_integrate_ms,
                              mapped_scan_age_sim_ms=(feedback.stamp - self.last_scan) / 1e6
                              if self.last_scan_received_ns is not None else None)
                if self.loop_graph:
                    revision, transform = self.loop_graph.latest
                    record.update(loop_revision=revision, map_from_odom=transform.tolist())
                if self.calibration:
                    record["body_check"] = body_check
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
            dispatch = time.monotonic_ns()
            await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, -up, 0))
            if record:
                ack = time.monotonic_ns()
                record["setpoint_rpc_ms"] = (ack - dispatch) / 1e6
                record["scan_reception_to_dispatch_ms"] = (dispatch - self.last_scan_received_ns) / 1e6 \
                    if self.last_scan_received_ns is not None else None
                record["setpoint_ned_m_s"] = [north, east, -up]
                log.write(json.dumps(record, separators=(",", ":")) + "\n")
                log.flush()
            await asyncio.sleep(0.05)
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        raise RuntimeError(f"Planner could not reach {goal.tolist()} from {position.tolist()}")
