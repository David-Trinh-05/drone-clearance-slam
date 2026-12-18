"""Compare complete ordered pair lists against an unmodified evo checkout."""

import argparse
import json
import math
from importlib.util import module_from_spec, spec_from_file_location
from itertools import product
from pathlib import Path

import numpy as np
from evo.core import filters


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    args = parser.parse_args()
    if not hasattr(filters, "_nearest_path_pairs") or args.original.samefile(
        filters.__file__
    ):
        raise RuntimeError(
            "Load the patched evo package and supply the original filters.py"
        )
    spec = spec_from_file_location("before", args.original)
    before = module_from_spec(spec)
    spec.loader.exec_module(before)
    if hasattr(before, "_nearest_path_pairs"):
        raise RuntimeError("Reference already contains the patch")

    counts = {}

    def check(group, xyz, delta, tol, all_pairs=True):
        poses = np.tile(np.eye(4, dtype=xyz.dtype), (len(xyz), 1, 1))
        poses[:, :3, 3] = xyz
        expected = before.filter_pairs_by_path(poses, delta, tol, all_pairs)
        actual = filters.filter_pairs_by_path(poses, delta, tol, all_pairs)
        if actual != expected:
            raise AssertionError((group, xyz, delta, tol, expected, actual))
        counts[group] = counts.get(group, 0) + 1

    def line(x):
        return np.column_stack([x, np.zeros((len(x), 2))])

    for n in range(6):
        for steps in product((0.0, 0.25, 0.5), repeat=n):
            xyz = line(np.cumsum([0.0, *steps]))
            for delta in (0.0, 0.125, 0.25, 0.5, 1.0, 1e20):
                for tol in (0.0, 0.125, delta):
                    check("short_paths", xyz, delta, tol)

    rng = np.random.default_rng(51)
    for dtype in (np.float32, np.float64):
        for _ in range(500):
            steps = rng.normal(size=(rng.integers(2, 100), 3)).astype(dtype)
            steps[rng.random(len(steps)) < 0.4] = 0
            xyz = np.cumsum(steps * 10.0 ** int(rng.integers(-7, 8)), axis=0)
            path = filters.geometry.accumulated_distances(xyz)
            delta = float(path[-1]) / 3
            gap = float(np.abs(path[1:] - path[0] - delta).min())
            for tol in (math.nextafter(gap, 0.0), gap, math.nextafter(gap, math.inf)):
                check("tolerance_" + dtype.__name__, xyz, delta, tol)
            check("consecutive", xyz, delta, gap, False)

    with np.errstate(invalid="ignore"):
        for value in (math.nan, math.inf, -math.inf):
            check("nonfinite", line([0.0, 1.0, value, 2.0]), 1.0, 0.1)
            check("nonfinite", line([0.0, 1.0, 2.0]), value, 0.1)
            check("nonfinite", line([0.0, 1.0, 2.0]), 1.0, value)

    print(json.dumps({"matched": counts, "total": sum(counts.values())}, indent=2))


if __name__ == "__main__":
    main()
