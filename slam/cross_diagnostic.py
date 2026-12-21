"""Post-hoc reference filters. Never use these subsets as a deployable policy."""

import argparse
from pathlib import Path

import numpy as np

from slam.cross_data import ARCHIVE, FLIGHTS
from slam.cross_study import distances, primary
from slam.robust_report import rows, write


def subsets(source):
    for name in FLIGHTS:
        with np.load(source / f"{name}.npz") as archive:
            track = dict(archive)
        records = [r for r in rows(source / f"{name}.csv") if int(r["motion"])]
        gaps = np.array([x["context"] for x in distances(track, records)])
        for subset, mask in (("known", np.isfinite(gaps)), ("within8", gaps <= 8), ("within2", gaps <= 2)):
            selected = [r for r, keep in zip(records, mask) if keep]
            # Only run the primary configuration. The masks use reference positions.
            yield {"subset": subset, **primary(name, track, selected)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    write(args.output / "diagnostic.csv", subsets(args.source))
