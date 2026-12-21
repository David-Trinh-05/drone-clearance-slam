"""Run place retrieval, ICP and delayed verification without loading reference data."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from slam.cross_data import ROUTES, graph
from slam.geometric_gate import AdjacentScans
from slam.place_data import ARCHIVE as PLACE
from slam.place_index import PlaceIndex, encode, yaw_deg
from slam.place_registration import grid_seed
from slam.robust_report import write
from slam.temporal_gate import POLICIES, TemporalGate
from slam.temporal_study import verify
from slam.transfer_loops import icp, project

AXES = ("x", "y", "z", "yaw")
METHODS = ("radial", "context")


def threshold():
    cfg = json.loads((PLACE / "calibration.json").read_text())
    if cfg["route"] != "06" or cfg["threshold"] != 0.667460566:
        raise ValueError("unexpected calibration")
    return cfg["threshold"]


def rankings(cache):
    stamps = cache["stamps"]
    pairs = [encode(cache[f"scan{i}"]) for i in range(len(stamps))]
    index = PlaceIndex(stamps, *map(np.stack, zip(*pairs)))
    cutoff = threshold()
    for j in range(len(stamps)):
        ranks = index.query(j, METHODS)
        if not ranks:
            continue
        best = ranks["context"]
        score = best.scores[0]
        yield dict(
            j=j,
            i=best.indices[0],
            score=score,
            degrees=yaw_deg(best.shifts[0]),
            **{m: " ".join(map(str, ranks[m].indices[:5])) for m in METHODS},
            selected=int(score >= cutoff),
        )


def initialize(path):
    global gate
    with np.load(path) as archive:
        cache = dict(archive)
    gate = TemporalGate(AdjacentScans(graph(cache), cache))


def measure(row):
    out = dict(
        row,
        overlap="",
        reason="cutoff",
        delay_s="",
        votes="",
        cycles="",
        **dict.fromkeys(AXES, ""),
        **dict.fromkeys(POLICIES, 0),
    )
    if not row["selected"]:
        return out
    i, j = row["i"], row["j"]
    a = gate.adjacent
    left, right = [a.cache[f"scan{k}"].astype(float) for k in (i, j)]
    fit = icp(left, right, grid_seed(left, right, row["degrees"]), 0.6)
    if fit is None:
        out.update(reason="registration")
        return out
    z = project(fit[0], a.tilt[i], a.tilt[j])
    checks = verify(gate, i, j, z)
    out.update(overlap=fit[1], **dict(zip(AXES, z)))
    out.update({k: checks[k] for k in ("reason", "delay_s", "votes", "cycles", *POLICIES)})
    return out


def run(name, folder, output, workers):
    path = folder / f"{name}.npz"
    with np.load(path) as cache:
        queries = list(rankings(cache))
        poses, stamps = cache["poses"], cache["stamps"]
    print(name, len(queries), "queries,", sum(q["selected"] for q in queries), "selected", flush=True)
    with ProcessPoolExecutor(workers, initializer=initialize, initargs=(path,)) as pool:
        records = list(pool.map(measure, queries, chunksize=3))
    output.mkdir(parents=True, exist_ok=True)
    write(output / f"{name}.csv", records)
    with np.load(folder / f"{name}-ref.npz") as ref:
        if not np.array_equal(stamps, ref["stamps"]):
            raise ValueError("reference clock mismatch")
        np.savez_compressed(output / f"{name}.npz", poses=poses, **dict(ref))
    print(name, "verified", sum(r["motion"] for r in records), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=ROUTES)
    args = parser.parse_args()
    for route in args.routes:
        run(route, args.folder, args.output, args.workers)
