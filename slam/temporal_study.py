"""Recompute the five temporal policies from frozen graphs, with optional candidate search."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.geometry_candidates import candidates
from slam.geometry_structure import support
from slam.geometry_study import Scorer, graph, identity, trials
from slam.native_graph import solve
from slam.robust_report import write
from slam.temporal_gate import POLICIES, TemporalGate, decisions
from slam.transfer_data import KITTI_ROUTES
from slam.transfer_loops import factors
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import KERNELS, model

ARCHIVE = Path("results/slam/temporal")


def inputs(name):
    if name == "kitti00":
        data = json.loads((ARCHIVE / "kitti00.json").read_text())
        if data["name"] != name:
            raise ValueError("unexpected sequence")
        return data
    return graph(name)


def compact(data, cache, path):
    pairs = [(e["start"], e["end"]) for e in data["loops"]]
    if data["name"] == "kitti07":
        pairs.append((66, 92))
    if data["name"] == "kitti00":
        # Archive both distant false accepts for replay after the transfer evaluation.
        pairs.extend([(12, 56), (58, 156)])
    keys = {
        f"scan{k}"
        for i, j in pairs
        for t, w in ((i, 3), (j, 2))
        for k in range(max(0, t - w), min(len(data["odom"]), t + w + 1))
    }
    np.savez_compressed(
        path, poses=cache["poses"], stamps=cache["stamps"], **{k: cache[k] for k in sorted(keys)}
    )


def verify(gate, i, j, z):
    geometry = gate.adjacent.check(i, j, z)
    end = min(j + 2, len(gate.poses) - 1)
    votes = gate.check(i, j, z, end)
    verdict = decisions(geometry.accepted, votes)
    result = {
        "context": int(bool(votes)),
        "delay_s": (gate.stamps[end] - gate.stamps[j]) if votes else "",
        "reason": geometry.reason,
        "votes": sum(v.supports for v in votes),
        "cycles": sum(v.consistent for v in votes),
        **{k: int(v) for k, v in verdict.items()},
    }
    for idx in range(4):
        vote = votes[idx] if votes else None
        for key in ("anchor", "coverage", "shift_m", "rotation_deg"):
            val = getattr(vote, key, None)
            result[f"{key}_{idx}"] = "" if val is None else val
    return result


def grid(edges):
    for idx, size, angle, degrees, trial in trials(edges):
        for k, e in enumerate(trial):
            if e.loop and (idx < 0 or k == idx):
                yield identity(e, size, angle, degrees), (e.start, e.end, e.transform)


def paired_trials(edges, checks):
    clean = {}
    records = iter(checks)
    for idx, size, angle, degrees, trial in trials(edges):
        selected = clean.copy()
        for k, e in enumerate(trial):
            if e.loop and (idx < 0 or k == idx):
                row = next(records)
                key = identity(e, size, angle, degrees)
                if any(str(v) != str(row[f]) for f, v in key.items()):
                    raise ValueError("out-of-order grid")
                selected[k] = row
        if idx < 0:
            clean = selected
        for policy in POLICIES:
            kept = [e for k, e in enumerate(trial) if not e.loop or int(selected[k][policy])]
            yield (
                {
                    **identity(None if idx < 0 else trial[idx], size, angle, degrees),
                    "policy": policy,
                    "loops": sum(e.loop for e in kept),
                },
                kept,
            )
    if next(records, None) is not None:
        raise ValueError("extra grid records")


def init_worker(data, scans):
    global _gate
    with np.load(scans) as cache:
        _gate = TemporalGate(AdjacentScans(data, dict(cache)))


def evaluate(job):
    return verify(_gate, *job)


def optimize(job):
    raw, edges, kernel = job
    return solve(raw, edges, kernel=kernel, method="batch-qr")[0]


def trajectory_rows(data, checks, scorer, pool):
    raw, edges = factors(data, 0)
    adjusted = reweight(edges, sigmas(model(), "motion", rates(raw, data["stamps"])))
    trials_to_run = [
        ({**key, "kernel": kernel}, (raw, kept, kernel))
        for key, kept in paired_trials(adjusted, checks)
        for kernel in KERNELS
    ]
    results = pool.map(optimize, (x[1] for x in trials_to_run), chunksize=4)
    for (key, _), poses in zip(trials_to_run, results, strict=True):
        metrics = scorer.trajectory(poses)
        if not np.isfinite(list(metrics.values())).all():
            raise ValueError("invalid score")
        yield {**key, **metrics}


def audit(data, cache, scorer, pool):
    proposals = list(candidates(data, cache))
    matched = [r for r in proposals if r["icp"]]
    jobs = [(r["start"], r["end"], np.array([r[f] for f in ("x", "y", "z", "yaw")])) for r in matched]
    results = list(pool.map(evaluate, jobs))
    adjacent = AdjacentScans(data, cache)
    for r, job, result in zip(matched, jobs, results, strict=True):
        if result["geometry"] != r["verified"]:
            raise ValueError("geometry disagrees with candidate audit")
        r.update(scorer.measurement(*job))
        r["upright"] = int(result["geometry"] and support(adjacent, *job)["wall_pass"])
        r.update(result)
    if not matched:
        raise ValueError("no ICP survivors")
    for row in proposals:
        # ICP failures have no registration or downstream verdict.
        yield {key: row.get(key, "") for key in matched[0]}


def run(root, name, output, scans, workers, full=False):
    data = inputs(name)
    file = scans / f"{name}.npz"
    _, edges = factors(data, 0)
    if not data["loops"]:
        raise ValueError("no original loops")
    grid_rows = list(grid(edges))
    with ProcessPoolExecutor(workers, initializer=init_worker, initargs=(data, file)) as pool:
        checks = list(pool.map(evaluate, (job for _, job in grid_rows)))
        scorer = Scorer(root, data)
        records = [
            {**key, **check, **scorer.measurement(*job)}
            for (key, job), check in zip(grid_rows, checks, strict=True)
        ]
        write(output / f"{name}-checks.csv", records)
        print(name, len(records), "checks", flush=True)
        if full:
            with np.load(file) as cache:
                proposals = list(audit(data, dict(cache), scorer, pool))
            write(output / f"{name}-candidates.csv", proposals)
            print(name, len(proposals), "queries", flush=True)
        solutions = list(trajectory_rows(data, records, scorer, pool))
        write(output / f"{name}-solves.csv", solutions)
        print(name, len(solutions), "solves", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--full-scans", type=Path)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--routes", nargs="+", choices=KITTI_ROUTES, default=KITTI_ROUTES)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for name in args.routes:
        run(
            args.root,
            name,
            args.output,
            args.full_scans or ARCHIVE,
            args.workers,
            args.full_scans is not None,
        )
