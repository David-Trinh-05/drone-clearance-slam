"""Score the archived retrieval decisions and replay the unchanged and perturbed chains."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.cross_data import ALL_FLIGHTS, ARCHIVE, ROUTES, TRANSFER, graph
from slam.cross_front import AXES, METHODS, threshold
from slam.native_graph import solve
from slam.place_index import EXCLUDE_S
from slam.robust_report import rows, write
from slam.temporal_gate import POLICIES
from slam.transfer_loops import factors, rigid
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import model


def distances(track, records):
    """Keep unlabeled candidates in the ranking, but never count one as a hit."""
    times = track["stamps"]
    xyz = np.full((len(times), 3), np.nan)
    xyz[track["valid"]] = track["xyz"]
    cutoff = threshold()
    for row in records:
        j, i = int(row["j"]), int(row["i"])
        n = np.searchsorted(times[:j], times[j] - EXCLUDE_S, side="right")
        d = np.linalg.norm(xyz[:n] - xyz[j], axis=1)
        if not 0 <= i < n or int(row["selected"]) != (float(row["score"]) >= cutoff):
            raise ValueError("invalid proposal")
        label = {"j": j, "i": i, "nearest": np.nanmin(d) if np.isfinite(d).any() else np.nan}
        for method in METHODS:
            ids = np.array(list(map(int, row[method].split())))
            if len(set(ids)) != min(n, 5) or len(ids) != min(n, 5) or min(ids) < 0 or max(ids) >= n:
                raise ValueError("invalid ranking")
            if method == "context" and ids[0] != i:
                raise ValueError("wrong top candidate")
            ranked = d[ids]
            label[method] = ranked[0]
            label[method + "5"] = np.nanmin(ranked) if np.isfinite(ranked).any() else np.nan
        yield label


def counts(name, records, labels, radius):
    summary = {
        "name": name,
        "radius": radius,
        "queries": len(records),
        "opportunities": sum(x["nearest"] <= radius for x in labels),
    }
    for key in ("radial", "radial5", "context", "context5"):
        summary[key] = sum(x[key] <= radius for x in labels)
    for p in ("selected", *POLICIES):
        d = np.array([x["context"] for r, x in zip(records, labels) if int(r[p])])
        yield dict(
            **summary,
            stage=p,
            accepted=len(d),
            unknown=int(np.isnan(d).sum()),
            hits=int((d <= radius).sum()),
            misses=int((d > radius).sum()),
        )


def position_errors(name, poses, data, track):
    positions = poses[:, :3].copy()
    if name in ALL_FLIGHTS:
        rotation = Rotation.from_euler("z", poses[:, 3]) * Rotation.from_quat(data["tilt"])
        positions += rotation.apply(PRISM_IN_BODY)
    x, y = positions[track["valid"]], track["xyz"]
    if len(y) < 3 or not np.isfinite(y).all():
        raise ValueError("insufficient reference")
    tr = rigid(x, y)
    return np.linalg.norm(x @ tr[:3, :3].T + tr[:3, 3] - y, axis=1)


def evaluate(name, track, data, speed, records, drift, stage, noise, kernel):
    data["loops"] = [
        {"start": int(r["i"]), "end": int(r["j"]), "transform": [float(r[k]) for k in AXES]}
        for r in records
        if stage != "odometry" and int(r[stage])
    ]
    raw, edges = factors(data, drift)
    poses = raw
    if data["loops"]:
        weighted = reweight(edges, sigmas(model(), noise, speed))
        poses = solve(raw, weighted, kernel=kernel, method="batch-qr")[0]
    err = position_errors(name, poses, data, track)
    return {
        "name": name,
        "frames": len(raw),
        "scored": len(err),
        "drift": drift,
        "stage": stage,
        "edges": len(data["loops"]),
        "solved": int(bool(data["loops"])),
        "noise": noise,
        "kernel": kernel,
        "rmse_m": np.sqrt(np.mean(err**2)),
        "p95_m": np.percentile(err, 95),
    }


def primary(name, track, records):
    data = graph(track)
    speed = rates(data["odom"], data["stamps"])
    return evaluate(name, track, data, speed, records, 0, "motion", "motion", "switch")


def measure(name, track, records):
    data = graph(track)
    speed = rates(data["odom"], data["stamps"])
    for drift in (0, 1):
        for stage in ("odometry", *POLICIES):
            variants = [("motion", k) for k in ("switch", "gaussian", "dcs")] + [("original", "switch")]
            if stage == "odometry":
                variants = [("none", "none")]
            for noise, kernel in variants:
                yield evaluate(name, track, data, speed, records, drift, stage, noise, kernel)


def passed(hits, misses, before, after):
    return bool(hits + misses > 0 and 100 * hits >= 95 * (hits + misses) and after <= before)


def study(source, output):
    output.mkdir(exist_ok=True, parents=True)
    retrieval, solutions, labels = [], [], []
    decision = {}
    for name in ROUTES:
        with np.load(source / f"{name}.npz") as archive:
            track = dict(archive)
        records = rows(source / f"{name}.csv")
        scored = list(distances(track, records))
        labels.extend(
            dict(name=name, **{k: v if np.isfinite(v) else "" for k, v in r.items()}) for r in scored
        )
        for radius in (2, 8):
            retrieval.extend(counts(name, records, scored, radius))
        solutions.extend(measure(name, track, records))
        final = retrieval[-1]
        before, after = [
            float(r["rmse_m"])
            for r in solutions
            if r["name"] == name
            and not r["drift"]
            and (
                r["stage"] == "odometry"
                or (r["stage"], r["noise"], r["kernel"]) == ("motion", "motion", "switch")
            )
        ]
        decision[name] = dict(
            transfer=name in TRANSFER,
            **{k: final[k] for k in ("accepted", "unknown", "hits", "misses")},
            odometry_m=before,
            motion_m=after,
            passed=passed(final["hits"], final["misses"], before, after),
        )
        print(name, decision[name], flush=True)
    write(output / "labels.csv", labels)
    write(output / "stages.csv", retrieval)
    write(output / "trajectories.csv", solutions)
    result = {"passed": all(decision[n]["passed"] for n in TRANSFER), "routes": decision}
    (output / "decision.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    study(args.source, args.output)
