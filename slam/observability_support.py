"""Post-hoc check of which loop IDs the z-axis gain threshold actually changes."""

import argparse
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.bounded import pairs
from slam.bounded_study import chain
from slam.cross_data import VIRAL
from slam.observability import vertical_support
from slam.observability_front import ARCHIVE
from slam.observability_study import measurements
from slam.robust_report import write


def audit(folder, names=VIRAL):
    for name in names:
        _, data, weights = measurements(name, folder)
        times = data["stamps"]
        released = [r["end"] + DELAY < len(times) for r in data["loops"]]
        w = weights[released]
        bypass = np.broadcast_to(np.eye(4), w.shape)
        for case in ("recorded", "unit", "vertical", "down"):
            poses = 2 * data["odom"] - chain(data, "vertical") if case == "down" else chain(data, case)
            events = list(stream(times, poses, data["loops"]))
            horizontal = np.array(list(pairs(events))) >= 0
            active = horizontal | (np.array(list(vertical_support(events, w))) >= 0)
            unrestricted = horizontal | (np.array(list(vertical_support(events, bypass))) >= 0)
            if np.any(active & ~unrestricted):
                raise ValueError("bypass must be a superset")
            removed = [
                str(e.proposal.j)
                for e, changed in zip(events, active != unrestricted, strict=True)
                if changed
            ]
            yield {
                "name": name,
                "case": case,
                "below_threshold": int(sum(w[:, 2, 2] < 0.5)),
                "admitted": int(active.sum()),
                "without_threshold": int(unrestricted.sum()),
                "removed_queries": " ".join(removed),
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    write(args.output / "support.csv", audit(args.front))
