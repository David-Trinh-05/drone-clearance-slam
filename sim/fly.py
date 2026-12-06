"""Track reference waypoints in PX4 SITL using truth or LiDAR–inertial feedback."""
import argparse
from contextlib import ExitStack
import asyncio
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from threading import Lock

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from mavsdk import System
from mavsdk.action import ActionError, ActionResult
from mavsdk.offboard import VelocityNedYaw

CLI = Path(__file__).with_name("cli.cjs")


class Truth:
    def __init__(self, model, record_attitude=False):
        self.lock = Lock()
        self.model = model
        self.latest = None
        self.trace = []
        self.pose_trace = [] if record_attitude else None
        self.recording = False
        self.node = Node()
        if not self.node.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", self.receive):
            raise RuntimeError("Cannot subscribe to Gazebo world poses")

    def receive(self, message):
        for pose in message.pose:
            if pose.name == self.model:
                # The merged X500 base_link is 0.24 m above the model frame.
                # Rotate the offset with the vehicle before adding it in world ENU.
                q = pose.orientation
                height = 0.24
                point = [
                    pose.position.x + height * 2 * (q.x * q.z + q.w * q.y),
                    pose.position.y + height * 2 * (q.y * q.z - q.w * q.x),
                    pose.position.z + height * (1 - 2 * (q.x**2 + q.y**2)),
                ]
                with self.lock:
                    self.latest = (time.monotonic(), point)
                    if self.recording:
                        self.trace.append(point)
                        if self.pose_trace is not None:
                            stamp = message.header.stamp
                            self.pose_trace.append([stamp.sec * 10**9 + stamp.nsec, *point, q.x, q.y, q.z, q.w])
                return

    def position(self):
        with self.lock:
            if self.latest is None or time.monotonic() - self.latest[0] > 0.5:
                raise RuntimeError("Missing or stale Gazebo model pose")
            return self.latest[1]


async def ready(stream, predicate):
    async for item in stream:
        if predicate(item):
            return
    raise RuntimeError("Telemetry ended")


async def arm_when_ready(drone):
    # PX4 can lose armability after its first ready notification while the
    # simulated estimator settles under CPU load. Respect each denial.
    for attempt in range(3):
        await asyncio.wait_for(ready(drone.telemetry.health(),
                                    lambda h: h.is_local_position_ok and h.is_armable), 15)
        try:
            await drone.action.arm()
            return
        except ActionError as error:
            if error._result.result != ActionResult.Result.COMMAND_DENIED or attempt == 2:
                raise
            await asyncio.sleep(1.0)


async def reach(drone, feedback, target, settle_time=0, lidar_feedback=False):
    end = time.monotonic() + 90
    inside_since = None
    last_update = time.monotonic()
    bias = [0.0, 0.0, 0.0]
    while time.monotonic() < end:
        error = [t - v for t, v in zip(target, feedback.position())]
        distance = math.hypot(*error)
        if distance < (0.035 if lidar_feedback else 0.08):
            if inside_since is None:
                inside_since = time.monotonic()
            if time.monotonic() - inside_since >= settle_time:
                await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                return
        else:
            inside_since = None
        now = time.monotonic()
        dt = min(now - last_update, 0.2)
        last_update = now
        for axis, delta in enumerate(error):
            if abs(delta) < 0.35:
                bias[axis] = max(-0.25, min(0.25, bias[axis] + 0.4 * delta * dt))
        # Preserve altitude authority even with a distant horizontal waypoint.
        planar_distance = math.hypot(error[0], error[1])
        gain = min(1.2, 0.55 / max(planar_distance, 1e-6))
        east, north = gain * error[0] + bias[0], gain * error[1] + bias[1]
        if lidar_feedback:
            # The warehouse legs are axis-aligned. Keep cross-track correction
            # active even when the along-track error saturates the speed command.
            east, north = (max(-0.28, min(0.28, 1.2 * e + b))
                           for e, b in zip(error[:2], bias[:2]))
        up = max(-0.55, min(0.55, 1.2 * error[2] + bias[2]))
        await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, -up, 0))
        await asyncio.sleep(0.05)
    raise TimeoutError(f"Could not reach waypoint {target}")


async def fly(args, output, resources):
    points = json.loads(subprocess.check_output(["node", str(CLI), "waypoints", args.route]))
    truth = Truth(args.model, record_attitude=bool(args.clearance_calibration or args.loop_closure))
    planner = None
    if args.plan:
        sys.path.insert(0, str(CLI.parent.parent))
        from planning.mission import WarehousePlanner
        planner = WarehousePlanner(args.plan, args.clearance_calibration)
    lidar_feedback = args.feedback != "truth"
    feedback = truth
    if lidar_feedback:
        from lio_feedback import LioFeedback
        feedback = LioFeedback(floor_aiding=args.feedback == "lio-floor",
                               scan_callback=planner.observe if planner else None)
        resources.callback(feedback.close)
        if args.loop_closure:
            from slam.live import LiveGraph
            planner.loop_graph = LiveGraph(feedback.node, args.plan)
            feedback.pose_callback = planner.loop_graph.publish
            resources.callback(planner.loop_graph.finish)
    drone = System(mavsdk_server_address=args.mavsdk_server)
    await drone.connect(system_address="udpin://127.0.0.1:14540")
    await asyncio.wait_for(ready(drone.core.connection_state(), lambda s: s.is_connected), 30)
    await asyncio.wait_for(ready(drone.telemetry.health(), lambda s: s.is_local_position_ok), 60)
    if lidar_feedback:
        feedback.wait_ready()
    x, y, z = feedback.position()
    if math.hypot(x, y) > 0.3 or abs(z) > 0.5:
        raise ValueError("Expected vehicle at warehouse ground spawn")
    await arm_when_ready(drone)
    try:
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await drone.offboard.start()
        await reach(drone, feedback, points[0], settle_time=2.0 if planner else 0.5,
                    lidar_feedback=lidar_feedback)
        with truth.lock:
            truth.recording = True
            truth.trace.append(truth.latest[1])
        if planner:
            planner.start_mapping()
            with (args.plan / "plan.jsonl").open("x") as log:
                for target in points[1:]:
                    await planner.reach(drone, feedback, target, log)
        else:
            for target in points[1:]:
                await reach(drone, feedback, target, lidar_feedback=lidar_feedback)
    finally:
        with truth.lock:
            truth.recording = False
            json.dump(truth.trace, output)
            output.flush()
            if truth.pose_trace is not None:
                (args.plan / "truth-pose.json").write_text(json.dumps(truth.pose_trace) + "\n")
        if args.feedback == "lio-floor":
            print(f"Applied {feedback.floor_updates} lidar floor height updates", flush=True)
        await drone.action.land()
        await asyncio.wait_for(ready(drone.telemetry.in_air(), lambda flying: not flying), 60)
        if planner:
            planner.save_map()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", choices=["short", "wide"])
    parser.add_argument("output", type=Path)
    parser.add_argument("--feedback", choices=["truth", "lio", "lio-floor"], default="truth")
    parser.add_argument("--plan", type=Path, help="write online planner logs to an existing directory")
    parser.add_argument("--clearance-calibration", type=Path, help="opt in to the calibrated X500 envelope")
    parser.add_argument("--loop-closure", action="store_true", help="run the graph and publish global correction")
    parser.add_argument("--mavsdk-server", help="address of an existing MAVSDK gRPC server")
    parser.add_argument("--model", default="x500_0")
    args = parser.parse_args()
    if args.loop_closure and not args.plan:
        parser.error("--loop-closure requires --plan")
    if args.clearance_calibration and not args.plan:
        parser.error("--clearance-calibration requires --plan")
    if args.plan and (args.feedback == "truth" or not args.plan.is_dir()):
        parser.error("--plan requires LiDAR–inertial feedback and an existing directory")
    with args.output.open("x") as output, ExitStack() as resources:
        asyncio.run(fly(args, output, resources))
