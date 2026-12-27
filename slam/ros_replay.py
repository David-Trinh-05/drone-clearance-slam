"""Send archived front-end measurements to a fresh ROS 2 backend, then score the replies."""

import argparse
import os
import subprocess
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path
from time import perf_counter_ns

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from clearance_slam.srv import PushKeyframe
from std_srvs.srv import Trigger

from slam.activation import DELAY
from slam.adaptive_front import ARCHIVE
from slam.adaptive_study import CASES, inputs
from slam.cross_data import EVALUATION
from slam.cross_study import position_errors
from slam.graph import compose, wrap
from slam.height_front import profile
from slam.robust_report import rows, write
from slam.ros_keyframe import request
from slam.ros_metrics import counters
from slam.yaw_model import rates, sigmas
from slam.yaw_study import model


@contextmanager
def backend(solver):
    # A unique namespace prevents resets from reaching a user's running graph.
    ns = f"/archive_{os.getpid()}"
    exe = Path(get_package_prefix("clearance_slam")) / "lib/clearance_slam/graph_node"
    proc = subprocess.Popen([str(exe), "--ros-args", "-r", f"__ns:={ns}", "-p", f"solver:={solver}"])
    try:
        rclpy.init(args=[])
        try:
            node = rclpy.create_node("archive_client", namespace=ns)
            try:
                push = node.create_client(PushKeyframe, "clearance_graph/push")
                reset = node.create_client(Trigger, "clearance_graph/reset")
                for client in (push, reset):
                    if not client.wait_for_service(timeout_sec=15):
                        raise RuntimeError(f"service not ready ({client.srv_name})")

                def call(request):
                    client = reset if isinstance(request, Trigger.Request) else push
                    future = client.call_async(request)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=15)
                    if not future.done():
                        raise TimeoutError(client.srv_name)
                    result = future.result()
                    if not result.success:
                        raise RuntimeError(str(result))
                    return result

                yield call, proc.pid
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def vector(p, q):
    if abs(q.x) + abs(q.y) > 1e-10 or abs(q.w**2 + q.z**2 - 1) > 1e-10:
        raise ValueError("expected unit yaw quaternion")
    return np.array([p.x, p.y, p.z, 2 * np.arctan2(q.z, q.w)])


def evaluate(call, name, case, source, expected, events, solver, timings):
    track, data, loops, weights, votes = source
    poses = profile(data, case)
    stamps = data["stamps"]
    # As in P5.14, the sensor noise classification precedes synthetic drift.
    noise = np.r_[0.0, sigmas(model(), "motion", rates(data["odom"], stamps))]
    candidates = {
        loop["end"] + DELAY: (loop, w, v) for loop, w, v in zip(loops, weights, votes[case], strict=True)
    }
    if len(candidates) != len(loops) or set(candidates) != set(events):
        raise ValueError("candidate timeline mismatch")
    call(Trigger.Request())
    output, steps = [], []
    inserted = vertical = 0
    for k, pose in enumerate(poses):
        req = request(k, stamps[k], pose, noise[k], candidates.get(k))
        start = perf_counter_ns()
        reply = call(req)
        elapsed = perf_counter_ns() - start
        if timings is not None:
            timings.append(
                {
                    "name": name,
                    "case": case,
                    "k": k,
                    "decision": reply.decision,
                    "elapsed_ns": elapsed,
                    "rss_kib": "",
                    "peak_kib": "",
                    "cpu_s": "",
                }
            )
        # Reference decisions enter only after the transaction is complete.
        decision, xy, z = reply.NONE, -1, -1
        if k in events:
            event = events[k]
            xy, z = int(event["xy_peer"]), int(event["old_peer"])
            decision = reply.REJECTED
            if int(event["inserted"]):
                inserted += 1
                decision = reply.HORIZONTAL
                if int(event["extra"]):
                    vertical += 1
                    decision = reply.VERTICAL
        observed = reply.decision, reply.xy_peer, reply.z_peer, reply.loop_count
        if observed != (decision, xy, z, inserted):
            raise ValueError(f"{name} {case} {k}: {observed} vs {(decision, xy, z, inserted)}")
        if (
            reply.pose.header.stamp != req.header.stamp
            or reply.pose.header.frame_id != "clearance_map"
            or reply.correction.header != reply.pose.header
            or reply.correction.child_frame_id != "clearance_odom"
        ):
            raise ValueError("frame or stamp mismatch")
        p, t = reply.pose.pose, reply.correction.transform
        emitted = vector(p.position, p.orientation)
        delta = compose(vector(t.translation, t.rotation), pose) - emitted
        delta[3] = wrap(delta[3])
        if not np.linalg.norm(delta) < 1e-9:
            raise ValueError("map_T_odom does not reconstruct the emitted pose")
        output.append(emitted)
        steps.append([reply.step_m, np.degrees(reply.step_rad)])
    errors = position_errors(name, np.array(output), data, track)
    if (inserted, vertical, len(errors)) != tuple(int(expected[k]) for k in ("inserted", "extra", "scored")):
        raise ValueError("incorrect replay counts")
    actual = np.array([np.sqrt(np.mean(errors**2)), np.percentile(errors, 95), *np.max(steps, axis=0)])
    keys = ["rmse_m", "p95_m", "max_step_m", "max_step_deg"]
    ref = np.array([float(expected[key]) for key in keys])
    if solver == "batch":
        np.testing.assert_allclose(actual, ref, atol=1e-6, rtol=0, err_msg=f"{name} {case}")
    if not np.isfinite(actual).all():
        raise ValueError("non-finite graph output")
    if not (actual[2] <= 0.050000001 and actual[3] <= 0.250000001):
        raise ValueError("step limit exceeded")
    return dict(
        name=name,
        case=case,
        keyframes=len(output),
        candidates=len(events),
        inserted=inserted,
        vertical=vertical,
        scored=len(errors),
        **dict(zip(keys, actual)),
        reference_rmse_m=ref[0],
        reference_p95_m=ref[1],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--names", nargs="+", choices=EVALUATION, default=EVALUATION)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--solver", choices=("batch", "isam2"), default="batch")
    parser.add_argument("--timings", type=Path, help="save ROS round trips and graph process counters")
    args = parser.parse_args()
    timings = [] if args.timings else None
    expected = {(r["name"], r["case"]): r for r in rows(ARCHIVE / "scores.csv") if r["policy"] == "adaptive"}
    events = defaultdict(dict)
    for r in rows(ARCHIVE / "events.csv"):
        events[r["name"], r["case"]][int(r["j"]) + DELAY] = r
    results = []
    with backend(args.solver) as (call, pid):
        baseline = counters(pid) if args.timings else None
        for name in args.names:
            source = inputs(name, ARCHIVE)
            for case in args.cases:
                key = name, case
                result = evaluate(call, name, case, source, expected[key], events[key], args.solver, timings)
                if timings:
                    memory = counters(pid)
                    memory["cpu_s"] -= baseline["cpu_s"]
                    timings[-1].update(memory)
                print(name, case, result["inserted"], f"{100 * result['rmse_m']:.4f} cm", flush=True)
                results.append(result)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write(args.output, results)
    if args.timings:
        args.timings.parent.mkdir(parents=True, exist_ok=True)
        write(args.timings, timings)
    if args.solver == "isam2":
        for r in results:
            if r["rmse_m"] - r["reference_rmse_m"] > 0.001 or r["p95_m"] - r["reference_p95_m"] > 0.002:
                raise ValueError(f"incremental replay exceeded error budget: {r}")


if __name__ == "__main__":
    main()
