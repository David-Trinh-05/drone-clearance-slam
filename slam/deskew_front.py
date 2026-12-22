"""Register the original pairs with identical seeds, then rerun the full search."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS, graph
from slam.cross_front import AXES, run
from slam.deskew import VARIANTS, prepare
from slam.place_registration import grid_seed
from slam.robust_report import rows, write
from slam.transfer_loops import icp, project


def setup(clouds):
    global bank, tilt
    bank = clouds
    tilt = Rotation.from_quat(graph(clouds["raw"])["tilt"])


def pair(r):
    i, j = int(r["i"]), int(r["j"])
    original = np.array([float(r[a]) for a in AXES])

    def points(mode):
        return [bank[mode][f"scan{k}"].astype(float) for k in (i, j)]

    seed = grid_seed(*points("raw"), float(r["degrees"]))
    out = []
    for mode in VARIANTS:
        fit = icp(*points(mode), seed, 0.6)
        z = project(fit[0], tilt[i], tilt[j]) if fit else original
        if mode == "raw" and (not fit or not np.allclose(z, original, rtol=0, atol=1e-8)):
            raise ValueError(f"raw replay mismatch {i} {j}")
        out.append(
            {
                "i": i,
                "j": j,
                "mode": mode,
                "fit": int(bool(fit)),
                "overlap": fit[1] if fit else "",
                **dict(zip(AXES, z)),
            }
        )
    return out


def example(name, folder, output, frames, selected):
    """Archive two timed sweeps for a small registration regression test."""

    def speed(row):
        return min(float(frames[int(row[k])]["speed_mps"] or -1) for k in ("i", "j"))

    fastest = max(selected, key=speed)
    ids = [int(fastest[k]) for k in ("i", "j")]
    with np.load(folder / f"{name}.npz") as f:
        start, xyz, offset = f["start"], f["xyz"], f["offset_ns"]
        parts = {"indices": ids, "lever": f["lever"], "duration_ns": f["duration_ns"][ids]}
        for k in ids:
            span = slice(*start[k : k + 2])
            parts[f"xyz{k}"] = xyz[span]
            parts[f"t{k}"] = offset[span]
    np.savez_compressed(output / f"{name}-example.npz", **parts)


def build(name, folder, output, workers):
    output.mkdir(exist_ok=True, parents=True)
    with np.load(CROSS / f"{name}.npz") as archive:
        clouds, frames = prepare(name, folder, archive)
    write(output / f"{name}-frames.csv", frames)
    print(name, "covered", sum(r["covered"] for r in frames), "/", len(frames), flush=True)
    selected = [r for r in rows(CROSS / f"{name}.csv") if int(r["motion"])]
    example(name, folder, output, frames, selected)
    with ProcessPoolExecutor(workers, initializer=setup, initargs=(clouds,)) as pool:
        pairs = [r for group in pool.map(pair, selected, chunksize=2) for r in group]
    print(name, len(pairs), "fits attempted", sum(r["fit"] for r in pairs), "successful", flush=True)
    write(output / f"{name}-pairs.csv", pairs)
    with TemporaryDirectory() as scratch:
        root = Path(scratch)
        np.savez(root / f"{name}.npz", **clouds["resampled"])
        with np.load(CROSS / f"{name}.npz") as archive:
            np.savez(root / f"{name}-ref.npz", **{k: archive[k] for k in ("stamps", "valid", "xyz")})
        run(name, root, root, workers)
        (output / f"{name}-search.csv").write_bytes((root / f"{name}.csv").read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--routes", nargs="+", choices=FLIGHTS, default=FLIGHTS)
    args = parser.parse_args()
    for route in args.routes:
        build(route, args.folder, args.output, args.workers)
