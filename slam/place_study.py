"""Score global retrieval, then calibrate one operating point using sequence 06 only."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.place_data import ARCHIVE, ROUTES
from slam.place_index import METHODS, PlaceIndex, yaw_deg
from slam.robust_report import write
from slam.transfer_loops import yaw

LIMIT_M = 8.0
ALIASES = {"00": [(12, 56), (58, 156)], "07": [(66, 92)]}


def index_for(folder, route):
    with np.load(folder / f"{route}-features.npz") as f:
        return PlaceIndex(f["stamps"], f["images"], f["histograms"])


def truth(folder, route, times):
    with np.load(folder / f"{route}-reference.npz") as f:
        if not np.array_equal(times, f["stamps"]):
            raise ValueError("timestamp mismatch")
        return f["xyz"], Rotation.from_quat(f["quat"])


def error_deg(a, b):
    return abs((a - b + 180) % 360 - 180)


def evaluate(folder, route):
    index = index_for(folder, route)
    rankings = [index.query(j) for j in range(len(index.times))]
    xyz, rot = truth(folder, route, index.times)
    queries, aliases = [], []
    for j, methods in enumerate(rankings):
        if not methods:
            continue
        n = len(methods["exhaustive"].indices)
        distances = np.linalg.norm(xyz[:n] - xyz[j], axis=1)
        closest = int(np.argmin(distances))
        ref_yaws = np.degrees(yaw(rot[:n].inv() * rot[j]))
        for method, rank in methods.items():
            ids = rank.indices
            i = int(ids[0])
            hits = np.flatnonzero(distances[ids] <= LIMIT_M)
            shift = yaw_deg(rank.shifts[0]) if rank.shifts is not None else None
            queries.append(
                {
                    "route": route,
                    "query": j,
                    "method": method,
                    "eligible": n,
                    "nearest": closest,
                    "nearest_m": distances[closest],
                    "revisit": int(distances[closest] <= LIMIT_M),
                    "best": i,
                    "score": rank.scores[0],
                    "distance_m": distances[i],
                    "first_hit": int(hits[0] + 1) if hits.size else 0,
                    "yaw_deg": shift,
                    "yaw_error_deg": error_deg(shift, ref_yaws[i]) if shift is not None else "",
                    "top5": " ".join(map(str, ids[:5])),
                }
            )
            for old, q in ALIASES.get(route, []):
                if j != q:
                    continue
                pos = np.flatnonzero(ids == old)
                aliases.append(
                    {
                        "route": route,
                        "query": j,
                        "target": old,
                        "method": method,
                        "separation_m": distances[old],
                        "rank": int(pos[0] + 1) if pos.size else "",
                        "pair_score": rank.scores[pos[0]] if pos.size else "",
                        "winner": i,
                        "winner_m": distances[i],
                        "winner_score": rank.scores[0],
                    }
                )
    return queries, aliases


def fit(records):
    if not records or any(r["route"] != "06" for r in records):
        raise ValueError("calibration is limited to 06")
    ordered = sorted((r for r in records if r["method"] == "context"), key=lambda r: -r["score"])
    best = None
    hits = 0
    for n, r in enumerate(ordered, 1):
        hits += int(r["first_hit"] == 1)
        if n < len(ordered) and ordered[n]["score"] == r["score"]:
            continue
        if hits >= 5 and hits * 100 >= 95 * n and (best is None or hits > best["correct"]):
            best = {"route": "06", "threshold": float(r["score"]), "correct": hits, "accepted": n}
    if best is None:
        raise ValueError("no eligible operating point")
    return best


def run(folder, output, calibrate=False):
    output.mkdir(parents=True, exist_ok=True)
    queries, aliases = evaluate(folder, "06")
    params = fit(queries)
    if calibrate:
        (output / "calibration.json").write_text(json.dumps(params, indent=2) + "\n")
        print(params)
        return
    if params != json.loads((ARCHIVE / "calibration.json").read_text()):
        raise ValueError("calibration changed")
    for route in ROUTES[1:]:
        result, pairs = evaluate(folder, route)
        queries.extend(result)
        aliases.extend(pairs)
        print(route, len(result) // len(METHODS), "queries", flush=True)
    for r in queries:
        r["accepted"] = int(r["score"] >= params["threshold"]) if r["method"] == "context" else ""
    write(output / "queries.csv", queries)
    write(output / "aliases.csv", aliases)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--features", type=Path, default=ARCHIVE)
    p.add_argument("--calibrate", action="store_true")
    args = p.parse_args()
    run(args.features, args.output, args.calibrate)
