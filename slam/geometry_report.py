"""Aggregate graph effects separately from reference-labelled registration errors."""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from slam.geometry_study import ARCHIVE
from slam.robust_report import rows, write
from slam.transfer_data import KITTI_TEST


def summary(folder):
    for name in KITTI_TEST:
        groups = defaultdict(dict)
        for row in rows(folder / f"{name}-solves.csv"):
            key = row["kernel"], float(row["bias_m"]), abs(int(row["yaw_deg"])), row["policy"]
            sample = row["edge"], row["angle_deg"], row["yaw_deg"]
            if sample in groups[key]:
                raise ValueError("duplicate trial")
            groups[key][sample] = row
        for (kernel, bias, yaw, policy), group in sorted(groups.items()):
            baseline = groups[kernel, bias, yaw, "unchanged"]
            if group.keys() != baseline.keys():
                raise ValueError("unmatched comparison")
            ate = np.array([float(r["ate_rmse_m"]) for r in group.values()])
            delta = ate - [float(baseline[k]["ate_rmse_m"]) for k in group]
            yield {
                "sequence": name,
                "kernel": kernel,
                "bias_m": bias,
                "abs_yaw_deg": yaw,
                "policy": policy,
                "cases": len(ate),
                "mean_ate_m": ate.mean(),
                "max_ate_m": ate.max(),
                "mean_rpe_m": np.mean([float(r["rpe_m"]) for r in group.values()]),
                "mean_rpe_deg": np.mean([float(r["rpe_deg"]) for r in group.values()]),
                "better": int((delta < 0).sum()),
                "worse": int((delta > 0).sum()),
                "no_loops": sum(int(r["loops"]) == 0 for r in group.values()),
            }


def confusion(folder):
    candidates = rows(folder / "candidates.csv")
    structural = rows(folder / "structure.csv")
    for name in KITTI_TEST:
        for kind in ("near", "distant", "grid"):
            group = [r for r in structural if r["sequence"] == name and r["kind"] == kind]
            total = (
                len(group)
                if kind == "grid"
                else sum(r["sequence"] == name and r["kind"] == kind for r in candidates)
            )
            correct = np.array([int(r["accurate"]) for r in group], dtype=bool)
            accepted = np.array([int(r["verified"]) for r in group], dtype=bool)
            upright = np.array([int(r["wall_pass"]) for r in group], dtype=bool)
            for method, keep in (("adjacent", accepted), ("adjacent+upright", accepted & upright)):
                yield {
                    "sequence": name,
                    "kind": kind,
                    "method": method,
                    "total": total,
                    "evaluated": len(group),
                    "kept_correct": int(sum(keep & correct)),
                    "kept_incorrect": int(sum(keep & ~correct)),
                    "rejected_correct": int(sum(~keep & correct)),
                    "rejected_incorrect": int(sum(~keep & ~correct)),
                }


def decision(folder):
    results = {}
    reports = rows(folder / "summary.csv")
    for name in KITTI_TEST:
        checks = rows(folder / f"{name}-checks.csv")
        original = [r for r in checks if not float(r["bias_m"]) and not int(r["yaw_deg"])]
        faults = [r for r in checks if float(r["bias_m"]) == 2.0]
        accepted = sum(int(r["verified"]) for r in original)
        rejected = sum(not int(r["verified"]) for r in faults)
        primary = {
            r["policy"]: r
            for r in reports
            if r["sequence"] == name and r["kernel"] == "switch" and float(r["bias_m"]) == 2.0
        }
        improved = all(
            float(primary["adjacent"][k]) < float(primary["unchanged"][k])
            for k in ("mean_ate_m", "max_ate_m")
        )
        if len(original) != ({"kitti05": 4, "kitti07": 1}[name]) or len(faults) != 8 * len(original):
            raise ValueError("incomplete test grid")
        results[name] = {
            "original": len(original),
            "kept": accepted,
            "faults_2m": len(faults),
            "rejected_2m": rejected,
            "mean_and_worst_lower": improved,
            "pass": accepted == len(original) and rejected >= 0.9 * len(faults) and improved,
        }
    return {"routes": results, "further_offline_evaluation": all(v["pass"] for v in results.values())}


def report(folder):
    write(folder / "summary.csv", summary(folder))
    write(folder / "confusion.csv", confusion(folder))
    outcome = decision(folder)
    (folder / "decision.json").write_text(json.dumps(outcome, indent=2) + "\n")
    return outcome


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=ARCHIVE)
    print(report(parser.parse_args().folder))
