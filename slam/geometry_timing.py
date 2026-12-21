"""Single-thread wall/CPU cost of verification with uncached neighbour maps."""

import argparse
import time
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.geometry_study import ARCHIVE, graph, identity, trials
from slam.robust_report import write
from slam.transfer_data import KITTI_TEST
from slam.transfer_loops import factors


def profile(scans=ARCHIVE):
    for name in KITTI_TEST:
        data = graph(name)
        _, edges = factors(data, 0)
        with np.load(scans / f"{name}.npz") as f:
            cache = dict(f)
        gate = AdjacentScans(data, cache)
        for repeat in range(3):
            for idx, size, angle, degrees, trial in trials(edges):
                if degrees or size not in (0.0, 2.0):
                    continue
                for k, e in enumerate(trial):
                    if e.loop and (idx < 0 or k == idx):
                        gate.center.cache_clear()
                        gate.neighbours.cache_clear()
                        t = time.perf_counter_ns()
                        c = time.process_time_ns()
                        result = gate.check(e.start, e.end, e.transform)
                        cpu = time.process_time_ns() - c
                        wall = time.perf_counter_ns() - t
                        yield {
                            "sequence": name,
                            "repeat": repeat,
                            **identity(e, size, angle, 0),
                            "reason": result.reason,
                            "wall_ms": wall / 1e6,
                            "cpu_ms": cpu / 1e6,
                        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    write(parser.parse_args().output, profile())
