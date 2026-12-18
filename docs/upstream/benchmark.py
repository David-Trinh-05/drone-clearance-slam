"""Compare two evo filters on the same paths. See README.md for setup."""

import argparse
import csv
import hashlib
import json
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from evo.core import filters


def compare(original, poses, delta, tol, trials=0):
    calls = [original, filters.filter_pairs_by_path]
    timings = [[], []]
    pairs = [None, None]
    for step in range(trials + 1):
        for i in (step % 2, 1 - step % 2):
            start = perf_counter_ns()
            pairs[i] = calls[i](poses, delta, tol, all_pairs=True)
            elapsed = perf_counter_ns() - start
            if step:
                timings[i].append(elapsed)
        if pairs[0] != pairs[1]:
            raise AssertionError((len(poses), delta, tol, step))
    return pairs[0], timings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path, help="unmodified evo/core/filters.py")
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--prefixes", type=Path, help="also time short eee_02 prefixes at 1 m"
    )
    args = parser.parse_args()
    spec = spec_from_file_location("before", args.original)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    original = module.filter_pairs_by_path

    if hasattr(module, "_nearest_path_pairs"):
        raise ValueError("Expected unmodified evo as the reference")
    if not hasattr(filters, "_nearest_path_pairs"):
        raise ValueError("Expected patched evo in the active environment")
    rng = np.random.default_rng(42)
    for trial in range(1000):
        n = rng.integers(1, 200)
        poses = np.tile(np.eye(4), (n, 1, 1))
        steps = rng.integers(-2, 3, size=(n, 3)).astype(float)
        steps[rng.random(n) < 0.3] = 0
        poses[:, :3, 3] = np.cumsum(steps, axis=0) * 10.0 ** rng.integers(-6, 7)
        compare(
            original,
            poses,
            rng.choice([0.0, 0.125, 1.0, 5.0, 1e20]),
            rng.choice([0.0, 0.1, 1e21]),
        )
    print("1000 randomized paths matched")
    with args.output.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            [
                "sequence",
                "poses",
                "delta_m",
                "tol_m",
                "pairs",
                "sha256",
                "trial",
                "original_ns",
                "proposed_ns",
            ]
        )
        for seq in ("eee_02", "eee_03"):
            data = np.loadtxt(f"results/odometry/{seq}.csv", delimiter=",", skiprows=1)
            poses = np.tile(np.eye(4), (len(data), 1, 1))
            poses[:, :3, 3] = data[:, 1:4]
            if args.prefixes and seq == "eee_02":
                with args.prefixes.open("w", newline="") as sizes:
                    scale = csv.writer(sizes, lineterminator="\n")
                    scale.writerow(
                        ["poses", "pairs", "trial", "original_ns", "proposed_ns"]
                    )
                    for n in (4, 16, 64, 256, 1024):
                        pairs, times = compare(original, list(poses[:n]), 1.0, 0.1, 20)
                        for i, (a, b) in enumerate(zip(*times, strict=True)):
                            scale.writerow([n, len(pairs), i, a, b])
                        a, b = np.median(times, axis=1) / 1e6
                        print(
                            "prefix",
                            n,
                            len(pairs),
                            f"{a:.4f} ms -> {b:.4f} ms, {a / b:.2f}x",
                        )
            for delta in (1, 5, 10):
                tol = delta * 0.1
                pairs, times = compare(original, list(poses), delta, tol, 20)
                digest = hashlib.sha256(json.dumps(pairs).encode()).hexdigest()
                for i, (a, b) in enumerate(zip(*times, strict=True)):
                    writer.writerow(
                        [seq, len(data), delta, tol, len(pairs), digest, i, a, b]
                    )
                a, b = np.median(times, axis=1) / 1e6
                print(seq, delta, len(pairs), f"{a:.3f} ms -> {b:.3f} ms, {a / b:.2f}x")


if __name__ == "__main__":
    main()
