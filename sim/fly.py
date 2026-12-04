"""Track reference waypoints in PX4 SITL using Gazebo ENU truth feedback."""
import argparse
import asyncio
import json
import math
import subprocess
import time
from pathlib import Path
from threading import Lock

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from mavsdk import System
from mavsdk.offboard import VelocityNedYaw

CLI = Path(__file__).with_name("cli.cjs")


class Truth:
    def __init__(self, model):
        self.lock = Lock()
        self.model = model
        self.latest = None
        self.trace = []
        self.recording = False
        self.node = Node()
        if not self.node.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", self.receive):
            raise RuntimeError("Cannot subscribe to Gazebo world poses")

    def receive(self, message):
        for pose in message.pose:
            if pose.name == self.model:
                point = [pose.position.x, pose.position.y, pose.position.z]
                with self.lock:
                    self.latest = (time.monotonic(), point)
                    if self.recording:
                        self.trace.append(point)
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


async def reach(drone, truth, target):
    end = time.monotonic() + 90
    while time.monotonic() < end:
        error = [t - v for t, v in zip(target, truth.position())]
        distance = math.hypot(*error)
        if distance < 0.08:
            await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
            return
        gain = min(0.8, 0.55 / distance)
        east, north, up = (gain * d for d in error)
        await drone.offboard.set_velocity_ned(VelocityNedYaw(north, east, -up, 0))
        await asyncio.sleep(0.05)
    raise TimeoutError(f"Could not reach waypoint {target}")


async def fly(args, output):
    points = json.loads(subprocess.check_output(["node", str(CLI), "waypoints", args.route]))
    truth = Truth(args.model)
    drone = System()
    await drone.connect(system_address="udpin://127.0.0.1:14540")
    await asyncio.wait_for(ready(drone.core.connection_state(), lambda s: s.is_connected), 30)
    await asyncio.wait_for(ready(drone.telemetry.health(), lambda s: s.is_local_position_ok), 60)
    x, y, z = truth.position()
    if math.hypot(x, y) > 0.3 or abs(z) > 0.5:
        raise ValueError("Expected vehicle at warehouse ground spawn")
    await drone.action.arm()
    try:
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await drone.offboard.start()
        await reach(drone, truth, points[0])
        with truth.lock:
            truth.recording = True
            truth.trace.append(truth.latest[1])
        for target in points[1:]:
            await reach(drone, truth, target)
    finally:
        with truth.lock:
            truth.recording = False
            json.dump(truth.trace, output)
            output.flush()
        await drone.action.land()
        await asyncio.wait_for(ready(drone.telemetry.in_air(), lambda flying: not flying), 60)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", choices=["short", "wide"])
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", default="x500_0")
    args = parser.parse_args()
    with args.output.open("x") as output:
        asyncio.run(fly(args, output))
