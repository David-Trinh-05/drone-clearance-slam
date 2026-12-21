"""Summarize paired graph solves and conditional candidate counts without mixing searches."""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from slam.geometry_study import identity, trials
from slam.robust_report import rows, write
from slam.temporal_gate import POLICIES
from slam.temporal_study import ARCHIVE, grid, inputs
from slam.transfer_data import KITTI_ROUTES, KITTI_TEST
from slam.transfer_loops import factors
from slam.yaw_study import KERNELS


def key(record):
    return (record["edge"], float(record["bias_m"]), int(record["angle_deg"]), int(record["yaw_deg"]))


def summary(folder):
    for name in KITTI_ROUTES:
        _, edges = factors(inputs(name), 0)
        expected = [
            key(identity(None if i < 0 else trial[i], s, a, d)) for i, s, a, d, trial in trials(edges)
        ]
        groups = defaultdict(dict)
        for r in rows(folder / f"{name}-solves.csv"):
            group = groups[r["kernel"], r["policy"]]
            if key(r) in group:
                raise ValueError("duplicate solve")
            group[key(r)] = r
        if set(groups) != {(k, p) for k in KERNELS for p in POLICIES} or any(
            list(g) != expected for g in groups.values()
        ):
            raise ValueError("incomplete paired experiment")
        for (kernel, policy), group in groups.items():
            batches = defaultdict(list)
            for case in group:
                batches[case[1], abs(case[3])].append(case)
            for (bias, yaw), cases in batches.items():
                selected = [group[c] for c in cases]
                ate = np.array([float(r["ate_rmse_m"]) for r in selected])
                diff = ate - [float(groups[kernel, "geometry"][c]["ate_rmse_m"]) for c in cases]
                yield {
                    "sequence": name,
                    "kernel": kernel,
                    "policy": policy,
                    "bias_m": bias,
                    "abs_yaw_deg": yaw,
                    "cases": len(cases),
                    "mean_ate_m": ate.mean(),
                    "max_ate_m": ate.max(),
                    "mean_rpe_m": np.mean([float(r["rpe_m"]) for r in selected]),
                    "mean_rpe_deg": np.mean([float(r["rpe_deg"]) for r in selected]),
                    "better_vs_geometry": int((diff < -1e-8).sum()),
                    "worse_vs_geometry": int((diff > 1e-8).sum()),
                    "no_loops": sum(r["loops"] == "0" for r in selected),
                }


def searches(folder, names):
    return [r for n in names for r in rows(folder / f"{n}-candidates.csv")]


def counts(sample, policy, context):
    passed = [r for r in sample if r["icp"] == "1"]
    evaluated = [r for r in passed if not context or r["context"] == "1"]
    accurate = [r for r in evaluated if int(r["accurate"])]
    false = [r for r in evaluated if not int(r["accurate"])]
    return {
        "queries": len(sample),
        "passed_icp": len(passed),
        "evaluated": len(evaluated),
        "accurate": len(accurate),
        "kept_accurate": sum(int(r[policy]) for r in accurate),
        "inaccurate": len(false),
        "kept_inaccurate": sum(int(r[policy]) for r in false),
    }


def confusion(folder):
    for name in KITTI_ROUTES:
        proposals = searches(folder, [name])
        for kind in ("near", "distant"):
            subset = [r for r in proposals if r["kind"] == kind]
            for context in (False, True):
                for p in (*POLICIES, "upright"):
                    yield {
                        "sequence": name,
                        "kind": kind,
                        "context_only": int(context),
                        "policy": p,
                        **counts(subset, p, context),
                    }


def assess(sample):
    near = [r for r in sample if r["kind"] == "near"]
    distant = [r for r in sample if r["kind"] == "distant"]
    correct = counts(near, "motion", True)
    a, b = correct["kept_accurate"], correct["accurate"]
    false = {
        p: [counts(s, p, True)["kept_inaccurate"] for s in (near, distant)] for p in ("geometry", "motion")
    }
    fewer = sum(false["motion"]) < sum(false["geometry"]) and all(
        x <= y for x, y in zip(false["motion"], false["geometry"], strict=True)
    )
    return {
        "near_kept": a,
        "near_accurate": b,
        "retention_pass": b > 0 and 100 * a >= 95 * b,
        "false_accepts_near_distant": false,
        "fewer_false_accepts": fewer,
    }


def decision(folder):
    dev = assess(searches(folder, KITTI_TEST))
    transfer = assess(searches(folder, ["kitti00"]))
    grid_results = {}
    for name in KITTI_ROUTES:
        checks = rows(folder / f"{name}-checks.csv")
        _, edges = factors(inputs(name), 0)
        if [key(r) for r in checks] != [key(k) for k, _ in grid(edges)]:
            raise ValueError("incomplete measurement grid")
        original = [r for r in checks if not float(r["bias_m"]) and not int(r["yaw_deg"])]
        faults = [r for r in checks if float(r["bias_m"]) == 2]
        grid_results[name] = {
            "original": len(original),
            "kept": sum(int(r["motion"]) for r in original),
            "faults_2m": len(faults),
            "rejected_2m": sum(1 - int(r["motion"]) for r in faults),
        }
    known = [r for r in searches(folder, ["kitti07"]) if (r["start"], r["end"]) == ("66", "92")]
    if len(known) != 1 or known[0]["geometry"] != "1":
        raise ValueError("missing regression pair")
    dev["rejected_66_92"] = known[0]["motion"] == "0"
    dev["pass"] = (
        dev["rejected_66_92"]
        and dev["retention_pass"]
        and sum(grid_results[n]["kept"] for n in KITTI_TEST) == 5
        and sum(grid_results[n]["rejected_2m"] for n in KITTI_TEST) == 40
    )
    transfer["pass"] = transfer["retention_pass"] and transfer["fewer_false_accepts"]
    return {
        "grid": grid_results,
        "regression_05_07": dev,
        "transfer_00": transfer,
        "passed_all_criteria": dev["pass"] and transfer["pass"],
    }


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
