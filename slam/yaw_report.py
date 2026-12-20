"""Regenerate held-out scores and apply the frozen decision rule from CSVs."""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from slam.robust_report import rows, write
from slam.transfer_data import KITTI_TEST
from slam.yaw_model import ARCHIVE, MODELS, sigmas
from slam.yaw_study import model


def calibration(errors, scales):
    if (
        not len(errors)
        or errors.shape != scales.shape
        or not np.isfinite(errors).all()
        or not np.isfinite(scales).all()
        or np.any(scales <= 0)
    ):
        raise ValueError("expected a positive yaw scale per finite residual")
    z = errors / scales
    nll = np.log(scales) + 0.5 * (np.log(2 * np.pi) + z**2)
    return {
        "count": len(z),
        "nll": nll.mean(),
        "mean_z2": np.mean(z**2),
        "inside_95": int((np.abs(z) <= 1.96).sum()),
        "coverage_95": np.mean(np.abs(z) <= 1.96),
        "rmse_rad": np.sqrt(np.mean(errors**2)),
    }


def diagnostics(folder):
    params = model()
    for name in KITTI_TEST:
        intervals = rows(folder / f"{name}-edges.csv")
        for group in ("all", "low", "turn"):
            selected = [r for r in intervals if group == "all" or r["group"] == group]
            if not selected:
                continue
            speed = np.array([float(r["rate_dps"]) for r in selected])
            errors = np.array([float(r["error_rad"]) for r in selected])
            for method in MODELS:
                yield {
                    "sequence": name,
                    "group": group,
                    "model": method,
                    **calibration(errors, sigmas(params, method, speed)),
                }


def summary(folder):
    for name in KITTI_TEST:
        groups = defaultdict(dict)
        for row in rows(folder / f"{name}.csv"):
            group = groups[row["drift"], row["kernel"], float(row["bias_m"]), row["model"]]
            key = row["edge"], int(row["angle_deg"])
            if key in group:
                raise ValueError("duplicate intervention")
            group[key] = row
        for (drift, kernel, bias, method), cases in sorted(groups.items()):
            paired = groups[drift, kernel, bias, "pooled"]
            if cases.keys() != paired.keys():
                raise ValueError("unpaired interventions")
            ate = np.array([float(r["ate_rmse_m"]) for r in cases.values()])
            delta = ate - [float(paired[k]["ate_rmse_m"]) for k in cases]
            worst = list(cases)[int(np.argmax(ate))]
            yield {
                "sequence": name,
                "drift": drift,
                "kernel": kernel,
                "bias_m": bias,
                "model": method,
                "cases": len(cases),
                "mean_ate_m": ate.mean(),
                "worst_ate_m": ate.max(),
                "worst_edge": worst[0],
                "worst_angle_deg": worst[1],
                "mean_rpe_m": np.mean([float(r["rpe_m"]) for r in cases.values()]),
                "mean_rpe_deg": np.mean([float(r["rpe_deg"]) for r in cases.values()]),
                "below_half": sum(float(r["weight"]) < 0.5 for r in cases.values()) if bias else "",
                "improved_vs_pooled": int((delta < 0).sum()),
                "worse_vs_pooled": int((delta > 0).sum()),
                "mean_delta_m": delta.mean(),
                "max_delta_m": delta.max(),
                "min_delta_m": delta.min(),
            }


def decide(scores, quality):
    primary = {
        (r["sequence"], r["model"], float(r["bias_m"])): r
        for r in scores
        if str(r["drift"]) == "0" and r["kernel"] == "switch"
    }
    nll = {(r["sequence"], r["model"]): float(r["nll"]) for r in quality if r["group"] == "all"}
    results = {}
    for name in KITTI_TEST:
        if (name, "pooled", 2.0) not in primary:
            results[name] = None
            continue
        differences = {}
        for metric, size, column in (
            ("mean_m", 2.0, "mean_ate_m"),
            ("worst_m", 2.0, "worst_ate_m"),
            ("control_m", 0.0, "mean_ate_m"),
        ):
            differences[metric] = round(
                float(primary[name, "motion", size][column]) - float(primary[name, "pooled", size][column]), 9
            )
        differences["nll"] = round(nll[name, "motion"] - nll[name, "pooled"], 9)
        results[name] = differences
    if any(r is None for r in results.values()):
        decision = "inconclusive"
    else:
        good = all(
            r["mean_m"] < 0 and r["worst_m"] <= 0 and r["control_m"] <= 0.01 and r["nll"] < 0
            for r in results.values()
        )
        decision = "pass" if good else "fail"
    return {"motion_minus_pooled": results, "promotion_criteria": decision}


def report(folder):
    write(folder / "summary.csv", summary(folder))
    write(folder / "quality.csv", diagnostics(folder))
    result = decide(rows(folder / "summary.csv"), rows(folder / "quality.csv"))
    (folder / "decision.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="?", type=Path, default=ARCHIVE)
    print(report(parser.parse_args().folder))
