"""Check that unusual numeric inputs retain the reference filter's behavior."""

import json
import sys
from importlib.util import module_from_spec, spec_from_file_location
from itertools import product
from pathlib import Path

import numpy as np
from evo.core import filters


def outcome(function, poses, delta, tolerance, all_pairs):
    try:
        return ("pairs", function(poses, delta, tolerance, all_pairs))
    except (IndexError, ValueError) as exc:
        # An empty sequence already raises in the reference implementation.
        if len(poses):
            raise
        return (type(exc).__name__, str(exc))


def compare(original):
    if original.samefile(filters.__file__) or not hasattr(
        filters, "_nearest_path_pairs"
    ):
        raise RuntimeError("Expected a separate original filter and patched import")
    spec = spec_from_file_location("original", original)
    before = module_from_spec(spec)
    spec.loader.exec_module(before)
    if hasattr(before, "_nearest_path_pairs"):
        raise RuntimeError("Reference already contains the patch")

    rng = np.random.default_rng(513)
    tiny = float(np.nextafter(0.0, 1.0))
    largest = float(np.finfo(float).max)
    matched = {"ordered_lists": 0, "empty_exceptions": 0}
    # Only compare outputs and exceptions. Extreme scales intentionally trigger
    # underflow and overflow while forming positions and cumulative distances.
    sizes = (0, 1, 2, 3, 8, 17, 127, 256)
    scales = (0.0, 1e-23, 1.0, 1e15, 1e155)
    deltas = (-1.0, 0.0, 1.0, tiny, largest, np.nan, np.inf)
    tolerances = (-0.1, 0.0, tiny, 1.0, largest, np.nan, np.inf)
    with np.errstate(all="ignore"):
        for dtype, size, scale in product((np.float32, np.float64), sizes, scales):
            poses = np.tile(np.eye(4, dtype=dtype), (size, 1, 1))
            poses[:, 0, 3] = np.cumsum(rng.integers(0, 4, size=size)) * scale
            for delta, tol, mode in product(deltas, tolerances, (False, True)):
                args = poses, delta, tol, mode
                expected = outcome(before.filter_pairs_by_path, *args)
                actual = outcome(filters.filter_pairs_by_path, *args)
                if expected != actual:
                    case = dtype, size, scale, delta, tol, mode
                    raise AssertionError((case, expected, actual))
                key = "ordered_lists" if expected[0] == "pairs" else "empty_exceptions"
                matched[key] += 1
    return matched


if __name__ == "__main__":
    print(json.dumps(compare(Path(sys.argv[1])), indent=2))
