"""Measure uncached descriptor construction and queries against resident features."""

import argparse
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from slam.place_data import ARCHIVE, ROUTES
from slam.place_index import encode, spectrum
from slam.place_study import index_for
from slam.robust_report import write


def benchmark(scans):
    for route in ROUTES:
        index = index_for(ARCHIVE, route)
        with np.load(scans / f"{route}.npz") as f:
            for j in range(len(index.times)):
                scan = f[f"scan{j}"]
                start = perf_counter_ns()
                image, _ = encode(scan)
                spectrum(image)
                image.mean(axis=1, dtype=float)
                elapsed = (perf_counter_ns() - start) * 1e-6
                if not np.allclose(spectrum(image), index.bank[j], rtol=0, atol=1e-10):
                    raise ValueError("cache mismatch")
                if not index.query(j, ("radial",)):
                    continue
                result = {"route": route, "query": j, "build_ms": elapsed}
                order = ("radial", "context", "exhaustive")
                samples = {k: [] for k in order}
                for repeat in range(3):
                    for method in order[repeat:] + order[:repeat]:
                        start = perf_counter_ns()
                        index.query(j, (method,))
                        samples[method].append((perf_counter_ns() - start) * 1e-6)
                yield {**result, **{k + "_ms": np.median(v) for k, v in samples.items()}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.output, benchmark(args.scans))
