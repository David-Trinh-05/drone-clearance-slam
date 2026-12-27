"""Audit request-level traces and summarize ROS latency, accuracy and process memory."""

import argparse
import csv
import gzip
from pathlib import Path

import numpy as np

from slam.robust_report import rows, write

SCANS = ("p6", "single", "parallel", "parallelb", "singleb", "p6b")
GRAPHS = ("batch1", "isam21", "isam22", "batch2", "batch3", "isam23")
ROOT = Path("results/ros2")


def verify_scores(scores, batch):
    baseline = rows(ROOT / "replay.csv")
    for ref, r in zip(baseline, scores, strict=True):
        for key in ("name", "case", "keyframes", "candidates", "inserted", "vertical", "scored"):
            if ref[key] != r[key]:
                raise ValueError(f"wrong {key} in {r}")
        for key, budget in (("rmse_m", 0.001), ("p95_m", 0.002)):
            delta = float(r[key]) - float(ref[key])
            if not np.isfinite(delta) or (abs(delta) > 1e-6 if batch else delta > budget):
                raise ValueError(f"accuracy regression in {r}")
        if not (0 <= float(r["max_step_m"]) <= 0.050000001 and 0 <= float(r["max_step_deg"]) <= 0.250000001):
            raise ValueError("step limit exceeded")


def collect(source, folder):
    """Archive raw timing data losslessly. All passes must use the same inputs."""
    folder.mkdir(exist_ok=False, parents=True)
    for run in (*SCANS, *GRAPHS):
        result = source / f"{run}.csv"
        if run in SCANS:
            if result.read_bytes() != (ROOT / "sbs_01.csv").read_bytes():
                raise ValueError("unexpected scan result")
        else:
            verify_scores(rows(result), run.startswith("batch"))
            if run.startswith("isam2") and result.read_bytes() != (source / "isam21.csv").read_bytes():
                raise ValueError("non-repeatable incremental score")
        raw = (source / "metrics" / f"{run}.csv").read_bytes()
        (folder / f"{run}.csv.gz").write_bytes(gzip.compress(raw, mtime=0))
    (folder / "isam2.csv").write_bytes((source / "isam21.csv").read_bytes())


def decisions():
    events = {}
    for r in rows(Path("results/slam/adaptive/events.csv")):
        key = (r["name"], r["case"], int(r["j"]) + 2)
        if key in events:
            raise ValueError("duplicate reference proposal")
        events[key] = 3 if int(r["extra"]) else 2 if int(r["inserted"]) else 1
    timeline = []
    for r in rows(ROOT / "replay.csv"):
        for k in range(int(r["keyframes"])):
            key = r["name"], r["case"], k
            timeline.append((*key, events.pop(key, 0)))
    if events:
        raise ValueError("unreleased reference event")
    return timeline


def summary(run, trace, timeline):
    graph = run in GRAPHS
    if graph:
        observed = [(r["name"], r["case"], int(r["k"]), int(r["decision"])) for r in trace]
        times = np.array([int(r["elapsed_ns"]) / 1e6 for r in trace])
        selected = np.array([r[-1] >= 2 for r in observed])
        expected = timeline
    else:
        observed = [(int(r["k"]), int(r["candidate"])) for r in trace]
        expected = [(int(r["k"]), int(bool(r["anchor"]))) for r in rows(ROOT / "sbs_01.csv")]
        times = np.array([float(r["elapsed_ms"]) for r in trace])
        selected = np.array([bool(r[-1]) for r in observed])
    if observed != expected or not np.isfinite(times).all() or np.any(times <= 0):
        raise ValueError(f"invalid timeline for {run}")
    tail = trace[-1]
    peak = float(tail["peak_kib"]) / 1024
    cpu = float(tail["cpu_s"])
    if not (0 < peak < np.inf and 0 < cpu < np.inf):
        raise ValueError("invalid process counters")
    return {
        "run": run,
        "path": "graph" if graph else "scans",
        "requests": len(trace),
        "selected": int(selected.sum()),
        "sum_s": times.sum() / 1000,
        "median_ms": np.median(times),
        "p95_ms": np.percentile(times, 95),
        "p99_ms": np.percentile(times, 99),
        "max_ms": times.max(),
        "selected_p95_ms": np.percentile(times[selected], 95),
        "other_p95_ms": np.percentile(times[~selected], 95),
        "peak_mib": peak,
        "cpu_s": cpu,
    }


def report(folder):
    verify_scores(rows(folder / "isam2.csv"), False)
    timeline = decisions()
    results = []
    for run in (*SCANS, *GRAPHS):
        with gzip.open(folder / f"{run}.csv.gz", "rt") as stream:
            trace = list(csv.DictReader(stream))
        results.append(summary(run, trace, timeline))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--collect", type=Path)
    parser.add_argument("--archive", type=Path, default=ROOT / "performance")
    args = parser.parse_args()
    if args.collect:
        collect(args.collect, args.output)
        folder = args.output
    else:
        folder = args.archive
    info = report(folder)
    args.output.mkdir(parents=True, exist_ok=True)
    write(args.output / "summary.csv", info)
    for line in info:
        print(line["run"], line["requests"], f"requests, p95 {line['p95_ms']:.3f} ms")
