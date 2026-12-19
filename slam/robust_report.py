"""Summarize individual solves and audit unperturbed edges separately from fitting."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import Edge, wrap
from slam.loop_stress import LIMIT, innovation, predictions
from slam.robust_study import SEQUENCES
from slam.transfer_data import SETTINGS, reference
from slam.transfer_loops import factors, project

ARCHIVE = Path("results/slam/robust")


def rows(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


def write(path, records):
    with path.open("w", newline="") as f:
        writer = None
        for row in records:
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=row, lineterminator="\n")
                writer.writeheader()
            writer.writerow(
                {k: round(float(v), 9) if isinstance(v, (np.floating, float)) else v for k, v in row.items()}
            )


def summary(folder):
    for name in SEQUENCES:
        groups = defaultdict(list)
        for row in rows(folder / f"{name}.csv"):
            groups[row["drift"], row["bias_m"], row["kernel"]].append(row)
        for (drift, size, method), group in sorted(groups.items()):

            def values(key, group=group):
                return [float(r[key]) for r in group if r[key] != ""]

            ate = values("ate_rmse_m")
            yield dict(
                sequence=name,
                drift=drift,
                bias_m=size,
                kernel=method,
                cases=len(group),
                raw_m=group[0]["raw_m"],
                mean_ate_m=np.mean(ate),
                worst_ate_m=max(ate),
                mean_delta_m=np.mean(values("delta_m")),
                **{
                    "mean_" + k: np.mean(values(k)) if values(k) else ""
                    for k in ("rpe_m", "rpe_deg", "displacement_m")
                },
                flagged=sum(x > LIMIT for x in values("innovation")) if float(size) else "",
                below_half=sum(x < 0.5 for x in values("weight")) if float(size) else "",
                wall_p50_ms=np.median(values("wall_ms")),
                wall_p95_ms=np.percentile(values("wall_ms"), 95),
                cpu_mean_ms=np.mean(values("cpu_ms")),
            )


def frozen(folder, name):
    if name in SETTINGS:
        data = json.loads((folder / f"{name}.json").read_text())
        return data, *factors(data, 0)
    data = json.loads(Path(f"results/slam/solver/{name}.json").read_text())
    edges = [
        Edge(r["start"], r["end"], np.array(r["transform"]), np.array(r["sigma"]), r["loop"])
        for r in data["edges"]
    ]
    return data, np.array(data["odom"]), edges


def audit(folder, root):
    for name in SEQUENCES:
        data, raw, edges = frozen(folder, name)
        if name in SETTINGS:
            valid, positions, rot = reference(root, name, np.array(data["stamps"]))
            indices = {i: k for k, i in enumerate(np.flatnonzero(valid))}
            tilt = Rotation.from_quat(data["tilt"])
            overlaps = {(e["start"], e["end"]): e["overlap"] for e in data["loops"]}
        for index, prediction in predictions(edges, len(raw)).items():
            edge = edges[index]
            i, j = edge.start, edge.end
            translation = angle = overlap = ""
            if name in SETTINGS:
                overlap = overlaps[i, j]
                if i in indices and j in indices:
                    a, b = indices[i], indices[j]
                    truth = np.eye(4)
                    truth[:3, :3] = (rot[a].inv() * rot[b]).as_matrix()
                    truth[:3, 3] = rot[a].inv().apply(positions[b] - positions[a])
                    diff = project(truth, tilt[i], tilt[j]) - edge.transform
                    translation = np.linalg.norm(diff[:3])
                    angle = abs(np.rad2deg(wrap(diff[3])))
            score = innovation(prediction, edge)
            yield {
                "sequence": name,
                "edge": f"{i}-{j}",
                "innovation": score,
                "flagged": int(score > LIMIT),
                "overlap": overlap,
                "reference_error_m": translation,
                "reference_yaw_deg": angle,
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=ARCHIVE)
    parser.add_argument("--references", type=Path, help="also audit loops against external pose references")
    args = parser.parse_args()
    write(args.folder / "summary.csv", summary(args.folder))
    if args.references:
        write(args.folder / "loops.csv", audit(args.folder, args.references))
