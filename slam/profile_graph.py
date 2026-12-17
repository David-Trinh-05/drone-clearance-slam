"""Profile complete frozen-graph solves. Each backend gets a separate Linux process."""
import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np

from slam.graph import Edge, optimize
from slam.native_graph import solve


def profile(raw, edges, repeats):
    samples = []
    for _ in range(repeats):
        start = time.perf_counter()
        cpu = time.process_time()
        poses = optimize(raw, edges)
        cpu_ms = 1000 * (time.process_time() - cpu)
        elapsed = 1000 * (time.perf_counter() - start)
        if not np.isfinite(poses).all():
            raise ValueError("non-finite baseline")
        hwm = next(line for line in Path("/proc/self/status").read_text().splitlines()
                   if line.startswith("VmHWM:"))
        samples.append([elapsed, cpu_ms, int(hwm.split()[1])])
    return poses, np.array(samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeats", default=100, type=int)
    args = parser.parse_args()
    data = json.loads(args.graph.read_text())
    raw = np.asarray(data["odom"])
    edges = [Edge(e["start"], e["end"], np.array(e["transform"]), np.array(e["sigma"]), e["loop"])
             for e in data["edges"]]
    with args.output.open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("solver", "trial", "elapsed_ms", "cpu_ms", "peak_kib", "max_xyz_delta_m"))
        for name in ("scipy", "batch", "isam2"):
            if name == "scipy":
                poses, times = profile(raw, edges, args.repeats)
                ref = poses
            else:
                poses, times = solve(raw, edges, method=name, repeats=args.repeats)
            delta = np.max(np.linalg.norm(poses[:, :3]-ref[:, :3], axis=1))
            for i, (ms, cpu, rss) in enumerate(times):
                writer.writerow((name, i+1, ms, cpu, int(rss), delta))


if __name__ == "__main__":
    main()
