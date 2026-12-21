"""Single-thread compute time for cold verifier maps, excluding original ICP and graph solves."""

import argparse
import time
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.robust_report import write
from slam.temporal_gate import POLICIES, TemporalGate, consensus
from slam.temporal_study import ARCHIVE, grid, inputs
from slam.transfer_data import KITTI_ROUTES
from slam.transfer_loops import factors


def accept(gate, policy, i, j, z):
    if policy != "temporal" and not gate.adjacent.check(i, j, z).accepted:
        return False
    if policy == "geometry":
        return True
    motion = policy == "motion"
    votes = gate.check(i, j, z, min(j + 2, len(gate.poses) - 1), register=motion)
    return bool(votes) and consensus(votes, motion=motion)


def profile(name):
    data = inputs(name)
    with np.load(ARCHIVE / f"{name}.npz") as cache:
        gate = TemporalGate(AdjacentScans(data, dict(cache)))
    for repeat in range(3):
        for key, job in grid(factors(data, 0)[1]):
            if key["yaw_deg"] or key["bias_m"] not in (0.0, 2.0):
                continue
            order = POLICIES[1:]
            for policy in order[repeat:] + order[:repeat]:
                gate.surfaces.cache_clear()
                gate.adjacent.center.cache_clear()
                gate.adjacent.neighbours.cache_clear()
                start = time.perf_counter_ns()
                keep = accept(gate, policy, *job)
                elapsed = time.perf_counter_ns() - start
                yield {
                    "sequence": name,
                    **key,
                    "repeat": repeat,
                    "policy": policy,
                    "kept": int(keep),
                    "wall_ms": elapsed / 1e6,
                }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--routes", nargs="+", default=KITTI_ROUTES, choices=KITTI_ROUTES)
    args = parser.parse_args()
    write(args.output, (r for name in args.routes for r in profile(name)))
