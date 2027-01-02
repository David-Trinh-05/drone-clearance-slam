"""Audit paced ROS scan transactions and measure the age of loop decisions."""

import argparse
from pathlib import Path

import numpy as np

from slam.activation import DELAY
from slam.robust_report import rows, write
from slam.ros_pacing import schedule

ROOT = Path("results/ros2/latency")
REFERENCE = Path("results/slam/adaptive")
RUNS = {"x1": ("recorded", 1), "x4": ("recorded", 4), "x8": ("recorded", 8), "z": ("vertical", 1)}


def reference(case):
    """Rebuild expected decisions from the earlier non-ROS experiment."""
    log = rows(ROOT.parent / "sbs_01.csv")
    count = 0
    events = iter(r for r in rows(REFERENCE / "events.csv") if r["name"] == "sbs_01" and r["case"] == case)
    for k, r in enumerate(log):
        decision = 0
        if r["query"]:
            event = next(events, None)
            if (
                event is None
                or (event["i"], event["j"]) != (r["anchor"], r["query"])
                or int(event["j"]) + DELAY != k
            ):
                raise ValueError(f"unmatched reference proposal at frame {k}")
            decision = 3 if int(event["extra"]) else 2 if int(event["inserted"]) else 1
            count += int(decision >= 2)
        r.update(decision=str(decision), loops=str(count))
    if next(events, None) is not None:
        raise ValueError("reference proposals left over")
    return log


def measurements(trace, stamps, rate, expected, *, delays=(DELAY,)):
    """All offsets use one monotonic clock. Each request waits for its predecessor."""
    due = schedule(stamps, rate)
    for k, (r, ref, offset) in enumerate(zip(trace, expected, due, strict=True)):
        if int(r["k"]) != k or any(r[key] != ref[key] for key in ref):
            raise ValueError(f"changed scan or decision at frame {k}")
        if float(r["rate"]) != rate or int(r["due_ns"]) != offset:
            raise ValueError(f"wrong replay schedule at frame {k}")

    def col(name):
        return np.array([int(r[name]) for r in trace], dtype=np.int64)

    begin, send, end = map(col, ["begin_ns", "send_ns", "end_ns"])
    if np.any(begin < due) or np.any(begin[1:] < end[:-1]) or np.any(send < begin) or np.any(end <= send):
        raise ValueError("out-of-order transaction")
    candidate = col("decision") > 0
    k = np.flatnonzero(candidate)
    queries = np.array([int(trace[i]["query"]) for i in k], dtype=int)
    if np.any(queries < 0) or not np.isin(k - queries, delays).all():
        raise ValueError("unexpected look-ahead")
    # Count later scheduled frames strictly before this response. Finishing
    # exactly on the next release is on time. The final frame has no deadline.
    backlog = np.maximum(0, np.searchsorted(due, end, side="left") - np.arange(1, len(due) + 1))
    return {
        "candidate": candidate,
        "inserted": col("decision") >= 2,
        "release_s": due / 1e9,
        "backlog": backlog,
        "late_ms": (begin - due) / 1e6,
        "prepare_ms": (send - begin) / 1e6,
        "service_ms": (end - send) / 1e6,
        "response_ms": (end - due) / 1e6,
        "window_ms": (due[k] - due[queries]) / 1e6,
        "age_ms": (end[k] - due[queries]) / 1e6,
    }


def load(folder, run):
    case, rate = RUNS[run]
    with np.load(REFERENCE / "sbs_01.npz") as f:
        stamps = f["stamps"]
    return measurements(rows(folder / f"{run}.csv"), stamps, rate, reference(case))


def summary(run, m):
    case, rate = RUNS[run]
    backlog = m["backlog"]
    selected = m["candidate"]
    inserted = m["inserted"][selected]
    report = {
        "run": run,
        "case": case,
        "rate": rate,
        "frames": len(selected),
        "proposals": int(selected.sum()),
        "insertions": int(inserted.sum()),
        "intervals": len(selected) - 1,
        "overruns": int(np.count_nonzero(backlog)),
        "peak_pending": int(backlog.max()),
        "finish_lag_ms": m["response_ms"][-1],
    }
    for key in ("late", "prepare", "service", "response", "window", "age"):
        report[f"{key}_p95_ms"] = np.percentile(m[f"{key}_ms"], 95)
    report["age_median_ms"] = np.median(m["age_ms"])
    report["median_window_pct"] = np.median(100 * m["window_ms"] / m["age_ms"])
    report["insert_age_p95_ms"] = np.percentile(m["age_ms"][inserted], 95) if inserted.any() else ""
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=ROOT)
    args = parser.parse_args()
    report = [summary(run, load(args.source, run)) for run in RUNS]
    args.output.mkdir(parents=True, exist_ok=True)
    write(args.output / "summary.csv", report)
    for r in report:
        print(
            f"{r['run']}: {r['overruns']}/{r['intervals']} overruns, P95 decision age {r['age_p95_ms']:.1f} ms"
        )


if __name__ == "__main__":
    main()
