"""Verify portfolio claims against archived trajectories and telemetry."""
import argparse
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

from planning.clearance import measure, sweep
from planning.score_body import load_trace, warehouse_reference

PROJECT = Path(__file__).resolve().parents[1]


def check(path, label, profile):
    with gzip.open(path / f"{label}-truth.json.gz", "rb") as stream:
        result = subprocess.run(["node", PROJECT / "sim/accept.cjs", "wide", "/dev/stdin", "0.04"],
                                input=stream.read(), capture_output=True)
    assert (result.returncode == 0) == isinstance(profile["acceptance"], dict)
    if not result.returncode:
        actual = json.loads(result.stdout)
        expected = profile["acceptance"]
        for field in ("samples", "waypoints_reached", "nearest"):
            assert actual[field] == expected[field]
        for field in ("length_m", "minimum_lower_m", "minimum_upper_m", "position_enu"):
            np.testing.assert_allclose(actual[field], expected[field], atol=1e-9)

    trace = load_trace(path / f"{label}-truth-pose.json.gz")
    spheres, pad = sweep(trace[:, 1:4], trace[:, 4:])
    clearance = measure(warehouse_reference(), spheres, pad)
    np.testing.assert_allclose([clearance.lower, clearance.upper], profile["body_clearance_interval_m"])
    if profile["accepted"]:
        assert clearance.lower >= 0.04
        assert [e["landed"] for e in profile["land_events"]] == [True, False, True]

    with gzip.open(path / f"{label}-plan.jsonl.gz", "rt") as f:
        plans = [row for line in f if "status" in (row := json.loads(line))]
    assert dict(Counter(r["status"] for r in plans)) == profile["plan_status"]
    assert sorted({r["loop_revision"] for r in plans}) == profile["controller_observed_revisions"]
    times = [p["scan_reception_to_dispatch_ms"] for p in plans if p["scan_reception_to_dispatch_ms"] is not None]
    stat = profile["metrics_ms"]["scan_reception_to_dispatch_ms"]
    assert len(times) == stat["count"]
    np.testing.assert_allclose(np.percentile(times, [50, 95, 99]), [stat[p] for p in ("p50","p95","p99")])

    graph = np.load(path / f"{label}-pose-graph.npz")
    assert len(graph["odom"]) == len(graph["optimized"]) == profile["keyframes"]
    np.testing.assert_allclose(graph["odom"][0], graph["optimized"][0])
    with gzip.open(path / f"{label}-loop-report.json.gz", "rt") as f:
        events = [e for e in json.load(f)["candidates"] if e["result"] == "accepted"]
    assert events == profile["accepted_loops"]
    for event in events:
        np.testing.assert_equal(event["odom_pose_before"], event["odom_pose_after"])
    print(f"{label}: {len(plans)} decisions, {len(events)} loop edges, {clearance.lower:.3f} m bound")


def verify(root):
    receipts = root / "results/slam"
    profile = json.loads((receipts / "flight-profile.json").read_text())
    for label in ("nominal","loaded"):
        check(receipts, label, profile[label])
    assert profile["nominal"]["accepted"] and profile["loaded"]["accepted"]
    assert profile["loaded"]["workload"][-1]["mean_cpu_cores"] > 3.0
    witness = json.loads((receipts / "tf-observed.json").read_text())
    assert witness["frames"] == ["clearance_map", "clearance_odom"]
    assert witness["local_body_tf_also_observed"]
    assert any(np.allclose(e["map_correction"][:3], witness["position_xyz"], atol=1e-9)
               for e in profile["loaded"]["accepted_loops"])
    replay = json.loads((receipts / "replay-profile.json").read_text())
    digest = hashlib.sha256((root / "results/odometry/eee_03.csv").read_bytes()).hexdigest()
    assert replay["odometry_csv_sha256"] == digest
    for label in ("recorded","drift"):
        assert replay[label]["keyframes"] > 0
        assert replay[label]["accepted_loops"] == sum(
            e["result"] == "accepted" for e in replay[label]["candidates"]
        )
    benchmark = json.loads((root / "results/clearance/benchmark.json").read_text())
    assert benchmark["calibrated"]["adaptive"]["missions"] == benchmark["fixed_match"]["missions"] == 512
    for name in ("warehouse-replay.png","warehouse-replay.mp4","warehouse-preview.gif",
                 "warehouse-map.png","ntu-replay.png","latency.png"):
        assert (root / "media" / name).stat().st_size > 1000


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=PROJECT)
    verify(parser.parse_args().root)
