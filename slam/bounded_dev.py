"""Choose admission thresholds using the two previous flights only."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.activation_study import FLIGHTS, inputs, perturb
from slam.bounded import bounded, pairs
from slam.cross_study import position_errors
from slam.robust_report import write

GRID = tuple(product((0.12, 0.15, 0.18), (20, 30, 45), (False,))) + tuple(
    product((0.08, 0.10, 0.12, 0.15), (20, 30), (True,))
)


def trials(pool):
    for name in FLIGHTS:
        track, data = inputs(name, "search")
        t = data["stamps"]
        loops = [r for r in data["loops"] if r["end"] + DELAY < len(t)]
        for case in ("recorded", "unit"):
            poses = perturb(data, case)
            events = list(stream(t, poses, loops))
            for minimum, age, horizontal in GRID:
                mask = np.array(list(pairs(events, minimum, age, horizontal))) >= 0
                updates = solve_releases(data, poses, loops, mask, pool)
                output, _ = bounded(poses, updates)
                error = position_errors(name, output, data, track)
                yield {
                    "name": name,
                    "case": case,
                    "horizontal": int(horizontal),
                    "minimum_m": minimum,
                    "age_s": age,
                    "count": len(updates),
                    "first_s": t[min(updates)] - t[0] if updates else "",
                    "rmse_m": np.sqrt(np.mean(error**2)),
                }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with ThreadPoolExecutor(4) as pool:
        write(args.output, trials(pool))
