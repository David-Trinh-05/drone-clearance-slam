"""Replay fixed-pair and end-to-end graph scores and audit prism displacements."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS, graph
from slam.cross_front import AXES
from slam.cross_study import counts, distances, evaluate
from slam.deskew import ARCHIVE, VARIANTS
from slam.robust_report import rows, write
from slam.temporal_gate import lift
from slam.yaw_model import rates


def prism_distance(z, left, right):
    """Apply the graph measurement to the prism in the second body frame."""
    t = lift(z, left, right)
    return np.linalg.norm(t[:3, :3] @ PRISM_IN_BODY + t[:3, 3] - PRISM_IN_BODY)


def group(frames, i, j):
    if not all(int(frames[k]["covered"]) for k in (i, j)):
        return "gap"
    return "fast" if max(float(frames[k]["speed_mps"]) for k in (i, j)) >= 1.0 else "slow"


def audit(name, track, frames, pairs):
    tilt = Rotation.from_quat(graph(track)["tilt"])
    xyz = np.full((len(tilt), 3), np.nan)
    xyz[track["valid"]] = track["xyz"]
    for r in pairs:
        i, j = int(r["i"]), int(r["j"])
        actual = np.linalg.norm(xyz[j] - xyz[i])
        estimated = prism_distance([float(r[k]) for k in AXES], tilt[i], tilt[j])
        known = np.isfinite(actual)
        yield {
            "name": name,
            "i": i,
            "j": j,
            "mode": r["mode"],
            "speed": group(frames, i, j),
            "fit": r["fit"],
            "estimated_m": estimated,
            "actual_m": actual if known else "",
            "abs_error_m": abs(actual - estimated) if known else "",
        }


def summarize(name, errors):
    for speed in ("all", "slow", "fast", "gap"):
        for mode in VARIANTS:
            vals = [
                x["abs_error_m"]
                for x in errors
                if x["mode"] == mode and (speed == "all" or x["speed"] == speed) and x["abs_error_m"] != ""
            ]
            yield {
                "name": name,
                "speed": speed,
                "mode": mode,
                "known": len(vals),
                "mae_m": np.mean(vals) if vals else "",
                "median_m": np.median(vals) if vals else "",
            }


def keys(records):
    return [(int(r["i"]), int(r["j"])) for r in records if int(r["motion"])]


def configurations(raw, pairs, rerun):
    if [r["j"] for r in raw] != [r["j"] for r in rerun]:
        raise ValueError("incompatible query sets")
    groups = {"odometry": []}
    for mode in VARIANTS:
        group_rows = [dict(r, motion=1) for r in pairs if r["mode"] == mode]
        if keys(group_rows) != keys(raw):
            raise ValueError(f"changed pairs in {mode}")
        groups[mode] = group_rows
    groups["search"] = rerun
    return groups


def score(name, track, groups):
    data = graph(track)
    speed = rates(data["odom"], data["stamps"])
    old = set(keys(groups["raw"]))
    for drift in (0, 1):
        for mode, selected in groups.items():
            stage = "odometry" if mode == "odometry" else "motion"
            result = evaluate(name, track, data, speed, selected, drift, stage, "motion", "switch")
            current = set(keys(selected))
            yield {
                "mode": mode,
                "shared": len(old & current),
                "added": len(current - old),
                "removed": len(old - current) if current or mode == "search" else 0,
                **result,
            }


def route(name, source, output):
    with np.load(CROSS / f"{name}.npz") as f:
        track = dict(f)
    raw = rows(CROSS / f"{name}.csv")
    frames, pairs, rerun = (rows(source / f"{name}-{part}.csv") for part in ("frames", "pairs", "search"))
    if [int(r["k"]) for r in frames] != list(range(len(track["stamps"]))):
        raise ValueError("incompatible frames")
    groups = configurations(raw, pairs, rerun)
    errors = list(audit(name, track, frames, pairs))
    write(output / f"{name}-errors.csv", errors)
    scores = list(score(name, track, groups))
    stages = [
        {"mode": mode, **row}
        for mode, rr in (("raw", raw), ("search", rerun))
        for row in counts(name, rr, list(distances(track, rr)), 8)
    ]
    rmse = {r["mode"]: float(r["rmse_m"]) for r in scores if not r["drift"]}
    delta = rmse["both"] - rmse["raw"]
    failed = sum(not int(r["fit"]) for r in groups["both"])
    decision = {
        "frames": len(frames),
        "covered": sum(int(r["covered"]) for r in frames),
        "pairs": len(groups["raw"]),
        "both_failures": failed,
        "delta_m": round(delta, 9),
        "improved": delta < 0 and not failed,
        "beats_odometry": rmse["both"] < rmse["odometry"],
        "search_delta_m": round(rmse["search"] - rmse["raw"], 9),
    }
    print(name, decision, flush=True)
    return scores, stages, list(summarize(name, errors)), decision


def study(source, output):
    output.mkdir(exist_ok=True, parents=True)
    results = {n: route(n, source, output) for n in FLIGHTS}
    for idx, key in enumerate(("trajectories", "stages", "displacement")):
        write(output / f"{key}.csv", [r for n in FLIGHTS for r in results[n][idx]])
    decisions = {n: results[n][-1] for n in FLIGHTS}
    result = {"consistent_improvement": all(r["improved"] for r in decisions.values()), "flights": decisions}
    (output / "decision.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    study(args.source, args.output)
