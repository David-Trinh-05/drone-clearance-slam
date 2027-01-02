"""Replay the frozen KITTI measurement stress grid with different observation windows."""

import argparse
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.robust_report import rows, write
from slam.temporal_gate import PENDING, TemporalGate, verdict
from slam.temporal_study import ARCHIVE, grid, inputs
from slam.transfer_data import KITTI_ROUTES
from slam.transfer_loops import factors

MODES = ("fixed", "past", "strict", "adaptive")


def evaluate(name):
    data = inputs(name)
    with np.load(ARCHIVE / f"{name}.npz") as f:
        adjacent = AdjacentScans(data, dict(f))
    gate = TemporalGate(adjacent)
    checks = rows(ARCHIVE / f"{name}-checks.csv")
    _, edges = factors(data, 0)
    for (key, (i, j, z)), ref in zip(grid(edges), checks, strict=True):
        if any(str(v) != ref[k] for k, v in key.items()):
            raise ValueError("grid order changed")
        if j + 2 >= len(gate.poses):
            raise ValueError("incomplete comparison horizon")
        votes = gate.check(i, j, z, j + 2)
        geometry = adjacent.check(i, j, z).accepted
        past = adjacent.check(i, j, z, past=True).accepted
        fixed = geometry and verdict("fixed", votes)
        if fixed != bool(int(ref["motion"])) or geometry != bool(int(ref["geometry"])):
            raise ValueError(f"changed baseline at {key}")
        # All policies use the same registrations. Restrict each decision to
        # the votes that would be visible at its observation horizon.
        early = geometry and verdict("adaptive", votes[:3])
        yield {
            "sequence": name,
            **key,
            "fixed": int(fixed),
            "past": int(past and verdict("past", votes[:2])),
            "strict": int(geometry and verdict("strict", votes[:3])),
            "adaptive": int(fixed if early is PENDING else early),
            "deferred": int(early is PENDING),
            "accurate": ref["accurate"],
        }


def counts(records):
    for mode in MODES:
        accepted = [r for r in records if int(r[mode])]
        good = sum(int(r["accurate"]) for r in accepted)
        total = sum(int(r["accurate"]) for r in records)
        yield {
            "policy": mode,
            "accurate": total,
            "inaccurate": len(records) - total,
            "kept_accurate": good,
            "kept_inaccurate": len(accepted) - good,
            "missed_accurate": total - good,
        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    records = [r for name in KITTI_ROUTES for r in evaluate(name)]
    write(args.output / "grid.csv", records)
    write(args.output / "counts.csv", counts(records))
