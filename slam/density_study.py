"""Replay deskewed loops with matched information and subset controls."""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS, graph
from slam.cross_front import AXES
from slam.cross_study import position_errors
from slam.deskew import ARCHIVE as DESKEW
from slam.loop_density import PRIMARY, apply, moran, policies
from slam.native_graph import solve
from slam.robust_report import rows, write
from slam.transfer_loops import factors
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import model

ARCHIVE = Path("results/slam/density")
SOURCES = ("fixed", "search")


def load(name, source):
    if source == "fixed":
        selected = [r for r in rows(DESKEW / f"{name}-pairs.csv") if r["mode"] == "both"]
        if not all(int(r["fit"]) for r in selected):
            raise ValueError("incomplete deskew registration")
    elif source == "search":
        selected = [r for r in rows(DESKEW / f"{name}-search.csv") if int(r["motion"])]
    else:
        raise ValueError("unknown loop source")
    with np.load(CROSS / f"{name}.npz") as f:
        track = dict(f)
    data = graph(track)
    data["loops"] = [
        {"start": int(r["i"]), "end": int(r["j"]), "transform": [float(r[k]) for k in AXES]} for r in selected
    ]
    ids = np.array([[x["start"], x["end"]] for x in data["loops"]])
    if ids.min() < 0 or ids.max() >= len(track["stamps"]) or len(np.unique(ids, axis=0)) != len(ids):
        raise ValueError("invalid or duplicate endpoints")
    return track, data, ids


def chain(data, drift):
    raw, edges = factors(data, drift)
    scales = sigmas(model(), "motion", rates(data["odom"], data["stamps"]))
    return raw, reweight(edges, scales)


def trial(raw, edges, scale):
    active = scale > 0
    switches = np.zeros(len(scale))
    if not active.any():
        return raw, switches
    poses, _, fitted = solve(
        raw, apply(edges, scale), kernel="switch", method="batch-qr", return_switches=True
    )
    switches[active] = fitted
    return poses, switches


def replay(name, source, track, data, ids, drift, pool, output):
    times = track["stamps"][ids]
    runs = list(policies(times))
    raw, edges = chain(data, drift)

    def fit(setting):
        return trial(raw, edges, setting[-1])

    records = []
    fitted = []
    for index, ((policy, window, seed, scale), (poses, switches)) in enumerate(
        zip(runs, pool.map(fit, runs), strict=True)
    ):
        err = position_errors(name, poses, data, track)
        fitted.append(switches)
        records.append(
            {
                "name": name,
                "source": source,
                "drift": drift,
                "row": index,
                "policy": policy,
                "window_s": window,
                "seed": "" if seed is None else seed,
                "loops": int(np.count_nonzero(scale)),
                "nominal_sum": scale.sum(),
                "switched_sum": scale @ (switches**2),
                "rmse_m": np.sqrt(np.mean(err**2)),
                "p95_m": np.percentile(err, 95),
            }
        )
    np.savez_compressed(
        output / f"{name}-{source}-{drift}.npz",
        ids=ids,
        weights=np.stack([r[-1] for r in runs]),
        switches=np.stack(fitted),
    )
    return records


def audit(name, track, ids):
    measured = [r for r in rows(DESKEW / f"{name}-errors.csv") if r["mode"] == "both"]
    np.testing.assert_array_equal(ids, [[int(r["i"]), int(r["j"])] for r in measured])
    known = np.array([bool(r["actual_m"]) for r in measured])
    delta = [float(r["estimated_m"]) - float(r["actual_m"]) for r in measured if r["actual_m"]]
    return {"name": name, **moran(track["stamps"][ids[known]], delta)}


def summarize(records):
    fixed = {r["policy"]: r for r in records if int(r["window_s"]) in (0, PRIMARY) and r["seed"] == ""}
    result = {k: float(r["rmse_m"]) for k, r in fixed.items()}
    result["specific_gain"] = result["density"] < min(result["all"], result["uniform"])
    result["beats_odometry"] = result["density"] < result["odometry"]
    for label, compared in (("subset", "thin"), ("shuffle", "density")):
        dist = [float(r["rmse_m"]) for r in records if r["policy"] == label]
        result.update(
            {
                f"{label}_{key}": float(x)
                for key, x in zip(("min", "median", "max"), np.percentile(dist, [0, 50, 100]))
            }
        )
        result[f"{label}_better"] = sum(x < result[compared] for x in dist)
    return result


def study(output, workers):
    output.mkdir(exist_ok=True, parents=True)
    scores, stats, comparisons = [], [], []
    decision = {}
    with ThreadPoolExecutor(workers) as pool:
        for name in FLIGHTS:
            for source in SOURCES:
                track, data, ids = load(name, source)
                for drift in (0, 1):
                    records = replay(name, source, track, data, ids, drift, pool, output)
                    scores.extend(records)
                    summary = summarize(records)
                    comparisons.append({"name": name, "source": source, "drift": drift, **summary})
                    if source == "fixed" and not drift:
                        decision[name] = {k: summary[k] for k in ("specific_gain", "beats_odometry")}
                    print(name, source, drift, len(records), summary, flush=True)
                if source == "fixed":
                    stats.append(audit(name, track, ids))
    write(output / "scores.csv", scores)
    write(output / "comparison.csv", comparisons)
    write(output / "correlation.csv", stats)
    verdict = {
        "consistent_density_gain": all(x["specific_gain"] for x in decision.values()),
        "flights": decision,
    }
    (output / "decision.json").write_text(json.dumps(verdict, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    study(args.output, args.workers)
