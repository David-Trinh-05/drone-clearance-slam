"""Compare real scan decisions at equal replay rate, matching by anchor and query."""

import argparse
from pathlib import Path

import numpy as np

from slam.cross_data import graph
from slam.cross_study import position_errors
from slam.early_grid import MODES
from slam.robust_report import rows, write
from slam.ros_latency import REFERENCE, measurements, reference
from slam.temporal_gate import WINDOWS

ROOT = Path("results/ros2/early")
CASES = ("recorded", "vertical")


def delays(mode):
    return (1, 2) if mode == "adaptive" else (WINDOWS[mode],)


def validate(records, mode, case, ref):
    """Validate proposal order, releases, counters and the unchanged input stream."""
    events = {}
    previous = -1
    count = 0
    for k, (r, original) in enumerate(zip(records, ref, strict=True)):
        if (r["case"], r["verification"]) != (case, mode):
            raise ValueError("wrong run")
        if any(r[key] != original[key] for key in ("k", "returns", "deskewed")):
            raise ValueError("changed scan input")
        if mode == "fixed" and any(r[key] != original[key] for key in original):
            raise ValueError("fixed baseline changed")
        decision = int(r["decision"])
        if (
            decision not in range(4)
            or bool(decision) != bool(r["query"])
            or bool(decision) != bool(r["anchor"])
        ):
            raise ValueError("invalid proposal")
        count += int(decision >= 2)
        if int(r["loops"]) != count:
            raise ValueError("bad insertion count")
        if decision:
            i, j = int(r["anchor"]), int(r["query"])
            if not 0 < i < j or j <= previous or k - j not in delays(mode):
                raise ValueError(f"invalid release at {k}")
            previous = j
            events[i, j] = (k, decision)
    return events


def score(folder, mode, case, track):
    records = rows(folder / f"{mode}-{case}.csv")
    ref = reference(case)
    events = validate(records, mode, case, ref)
    poses = np.array([[float(r[f]) for f in ("x", "y", "z", "yaw")] for r in records])
    if not np.isfinite(poses).all():
        raise ValueError("invalid pose")
    errors = position_errors("sbs_01", poses, graph(track), track)
    info = {
        "case": case,
        "policy": mode,
        "proposals": len(events),
        "inserted": int(records[-1]["loops"]),
        "scored": len(errors),
        "rmse_m": np.sqrt(np.mean(errors**2)),
        "p95_m": np.percentile(errors, 95),
    }
    if mode == "fixed":
        baseline = next(
            r for r in rows(ROOT.parent / "replay.csv") if r["name"] == "sbs_01" and r["case"] == case
        )
        for key in ("scored", "rmse_m", "p95_m"):
            if abs(info[key] - float(baseline[key])) > 1e-6:
                raise ValueError("fixed trajectory changed")
    if case == "vertical":
        return events, info, None
    clock = rows(folder / f"{mode}-clock.csv")
    expected = [{key: r[key] for key in ref[0]} for r in records]
    metrics = measurements(clock, track["stamps"], 1, expected, delays=delays(mode))
    return events, info, metrics


def report(folder):
    with np.load(REFERENCE / "sbs_01.npz") as f:
        track = dict(f)
    scores, times, pairs = [], [], []
    for case in CASES:
        runs = {mode: score(folder, mode, case, track) for mode in MODES}
        baseline = runs["fixed"][0]
        common = set.intersection(*(set(run[0]) for run in runs.values()))
        for mode, (events, info, m) in runs.items():
            matched = events.keys() & baseline.keys()
            info.update(
                retained=len(matched),
                extra=len(events.keys() - baseline.keys()),
                changed=sum(events[p][1] != baseline[p][1] for p in matched),
                earlier=sum(events[p][0] < baseline[p][0] for p in matched),
            )
            scores.append(info)
            if m is None:
                continue
            ages = dict(zip(events, m["age_ms"], strict=True))
            for (i, j), (k, decision) in events.items():
                pairs.append(
                    {
                        "policy": mode,
                        "anchor": i,
                        "query": j,
                        "release": k,
                        "decision": decision,
                        "common": int((i, j) in common),
                        "age_ms": ages[i, j],
                    }
                )
            times.append(
                {
                    "policy": mode,
                    "matched_all": len(common),
                    "matched_p95_ms": np.percentile([ages[p] for p in common], 95),
                    "age_p95_ms": np.percentile(m["age_ms"], 95),
                    "age_median_ms": np.median(m["age_ms"]),
                    "service_p95_ms": np.percentile(m["service_ms"], 95),
                    "overruns": np.count_nonzero(m["backlog"]),
                    "delay_0": sum(k == j for (_, j), (k, _) in events.items()),
                    "delay_1": sum(k == j + 1 for (_, j), (k, _) in events.items()),
                    "delay_2": sum(k == j + 2 for (_, j), (k, _) in events.items()),
                }
            )
    return {"scores": scores, "timing": times, "pairs": pairs}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", default=ROOT, type=Path)
    args = parser.parse_args()
    results = report(args.source)
    args.output.mkdir(parents=True, exist_ok=True)
    for name, data in results.items():
        write(args.output / f"{name}.csv", data)
    print((args.output / "timing.csv").read_text())
    print((args.output / "scores.csv").read_text())
