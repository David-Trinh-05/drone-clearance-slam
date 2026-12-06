"""Recompute phase-five flight acceptance, loop alignment and runtime percentiles."""
import argparse
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import platform
import subprocess

import numpy as np
from pyulog import ULog

from planning.clearance import measure, sweep
from planning.score_body import load_trace, warehouse_reference

PROJECT = Path(__file__).resolve().parents[1]
METRICS = ("elapsed_ms", "map_integration_ms", "setpoint_rpc_ms",
           "scan_reception_to_dispatch_ms", "mapped_scan_age_sim_ms")


def distribution(values):
    values = np.asarray([x for x in values if x is not None], dtype=float)
    if not len(values):
        return None
    return dict(count=len(values), **dict(zip(("p50", "p95", "p99", "max"),
                                             np.percentile(values, [50, 95, 99, 100]))))


def assess(trial):
    truth = load_trace(trial / "truth-pose.json")
    samples, padding = sweep(truth[:, 1:4], truth[:, 4:])
    clearance = measure(warehouse_reference(), samples, padding)
    check = subprocess.run(["node", PROJECT / "sim/accept.cjs", "wide", trial / "truth.json", "0.04"],
                           capture_output=True, text=True)
    if check.returncode == 0:
        acceptance = json.loads(check.stdout)
    else:
        acceptance = next((line.split(": ", 1)[-1] for line in check.stderr.splitlines()
                           if line.startswith("AssertionError")), check.stderr.strip())

    report = json.loads((trial / "loop-report.json").read_text())
    events = [e for e in report["candidates"] if e["result"] == "accepted"]
    data = np.load(trial / "pose-graph.npz")
    stamp = data["stamps_ns"]
    valid = (stamp >= truth[0, 0]) & (stamp <= truth[-1, 0])
    xyz = np.column_stack([np.interp(stamp[valid], truth[:, 0], values) for values in truth[:, 1:4].T])
    poses = {name: float(np.sqrt(np.mean(np.sum((data[name][valid, :3] - xyz) ** 2, axis=1))))
             for name in ("odom", "optimized")}
    with (trial / "plan.jsonl").open() as f:
        rows = [json.loads(line) for line in f]
    commands = [row for row in rows if "status" in row]
    load = trial / "cpu-load.jsonl"
    workload = [json.loads(line) for line in load.read_text().splitlines()] if load.exists() else []

    ulog = next((trial / "log").glob("*/*.ulg"))
    u = ULog(str(ulog), message_name_filter_list=["vehicle_land_detected"])
    landed = u.get_dataset("vehicle_land_detected").data
    flight_events = [dict(time_us=int(ts), landed=bool(state))
                     for i, (ts,state) in enumerate(zip(landed["timestamp"], landed["landed"]))
                     if not i or state != landed["landed"][i-1]]
    timed = {field: distribution([command[field] for command in commands]) for field in METRICS}
    integrations = {command["map_updates"]: command["map_integration_ms"] for command in commands
                    if command["map_integration_ms"] is not None}
    timed["map_integration_ms"] = distribution(integrations.values())
    revisions = [r["loop_revision"] for r in commands]
    return dict(
        accepted=check.returncode == 0 and clearance.lower >= 0.04
        and [event["landed"] for event in flight_events] == [True, False, True],
        acceptance=acceptance, keyframes=len(stamp), truth_matched_keyframes=int(valid.sum()),
        fixed_world_keyframe_position_rmse_m=poses,
        candidates=dict(Counter(e["result"] for e in report["candidates"])),
        accepted_loops=events, controller_observed_revisions=sorted(set(revisions)),
        local_step_on_revision_m=[
            float(np.linalg.norm(np.subtract(a["start_enu"], b["start_enu"])))
            for a,b in zip(commands, commands[1:]) if a["loop_revision"] != b["loop_revision"]
        ],
        max_logged_pose_gap_ms=float(np.diff(truth[:, 0]).max() * 1e-6),
        body_clearance_interval_m=[clearance.lower, clearance.upper],
        plan_status=dict(Counter(command["status"] for command in commands)),
        control_health_events=[row for row in rows if "event" in row],
        graph_worker_failure=report.get("worker_failure"),
        metrics_ms=timed, worker_keyframe_ms=distribution(report["keyframe_worker_ms"]),
        skipped_busy_scans=report["skipped_busy_scans"],
        workload=workload, land_events=flight_events,
        px4_revision=u.msg_info_dict["ver_sw"],
        px4_log_sha256=hashlib.file_digest(ulog.open("rb"), "sha256").hexdigest(),
    )


def archive(source, destination, label):
    for name in ("plan.jsonl", "truth-pose.json", "truth.json", "loop-report.json"):
        with (destination / f"{label}-{name}.gz").open("wb") as output:
            with gzip.GzipFile(filename="", mode="wb", fileobj=output, mtime=0) as stream:
                stream.write((source / name).read_bytes())
    (destination / f"{label}-pose-graph.npz").write_bytes((source / "pose-graph.npz").read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nominal", type=Path)
    parser.add_argument("load", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cpuinfo = Path("/proc/cpuinfo")
    cpu = next((line.split(":", 1)[1].strip() for line in cpuinfo.read_text().splitlines()
                if line.startswith("model name")), platform.processor())
    report = dict(machine=platform.machine(), cpu_model=cpu,
                  nominal=assess(args.nominal), loaded=assess(args.load))
    for source, name in ((args.nominal,"nominal"), (args.load,"loaded")):
        archive(source, args.output, name)
    (args.output / "flight-profile.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: dict(accepted=v["accepted"], loops=len(v["accepted_loops"]),
                              times=v["metrics_ms"]) for k,v in report.items() if isinstance(v,dict)}, indent=2))
