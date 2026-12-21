"""Summaries and locked operating-point decision for the place recognition study."""

import argparse
import json
from pathlib import Path

import numpy as np

from slam.place_data import ARCHIVE, ROUTES
from slam.place_history import history
from slam.place_index import METHODS
from slam.place_registration import SEEDS
from slam.robust_report import rows, write

TRANSFER = ("08", "09")


def count_hits(sample, k):
    return sum(0 < int(r["first_hit"]) <= k for r in sample)


def summarize(records):
    for route in ROUTES:
        group = [r for r in records if r["route"] == route]
        expected = [r["query"] for r in group if r["method"] == "context"]
        if not expected or len(expected) != len(set(expected)) or len(group) != len(expected) * len(METHODS):
            raise ValueError("incomplete or duplicate query grid")
        for method in METHODS:
            sample = [r for r in group if r["method"] == method]
            if [r["query"] for r in sample] != expected:
                raise ValueError("unpaired query")
            hits = [r for r in sample if r["first_hit"] == "1"]
            angles = [float(r["yaw_error_deg"]) for r in hits if r["yaw_error_deg"]]
            positive = sum(int(r["revisit"]) for r in sample)
            yield {
                "route": route,
                "method": method,
                "queries": len(sample),
                "revisits": positive,
                **{f"hits_{k}": count_hits(sample, k) for k in (1, 5, 10, 20)},
                **{f"recall_{k}": count_hits(sample, k) / positive if positive else "" for k in (1, 5, 10)},
                "median_yaw_deg": np.median(angles) if angles else "",
                "p95_yaw_deg": np.percentile(angles, 95) if angles else "",
            }


def operating(records):
    for route in ROUTES:
        data = [r for r in records if r["route"] == route and r["method"] == "context"]
        accepted = [r for r in data if int(r["accepted"])]
        hits = count_hits(accepted, 1)
        positive = sum(int(r["revisit"]) for r in data)
        yield {
            "route": route,
            "queries": len(data),
            "revisits": positive,
            "accepted": len(accepted),
            "correct": hits,
            "false": len(accepted) - hits,
            "false_without_revisit": sum(r["revisit"] == "0" for r in accepted),
            "precision": hits / len(accepted) if accepted else "",
            "recall": hits / positive if positive else "",
        }


def poses(records, reg):
    for route in ROUTES:
        expected = [(r["query"], r["best"]) for r in records if r["route"] == route and r["accepted"] == "1"]
        for seed in SEEDS:
            trial = [r for r in reg if r["route"] == route and r["seed"] == seed]
            if [(r["query"], r["best"]) for r in trial] != expected:
                raise ValueError("registration and accepted queries differ")
            keep = [r for r in trial if int(r["passed_icp"])]
            yield {
                "route": route,
                "seed": seed,
                "proposals": len(trial),
                "passed_icp": len(keep),
                "accurate": sum(int(r["accurate"]) for r in keep),
                "wrong_place_passed": sum(r["place_correct"] == "0" for r in keep),
                "median_error_m": np.median([float(r["error_m"]) for r in keep]) if keep else "",
            }


def decision(summary, operating_points):
    test = {(r["route"], r["method"]): r for r in summary if r["route"] in TRANSFER}
    top1 = {m: sum(test[n, m]["hits_1"] for n in TRANSFER) for m in ("radial", "context")}
    top5 = {n: test[n, "context"]["hits_5"] >= test[n, "radial"]["hits_5"] for n in TRANSFER}
    precision = {
        r["route"]: r["correct"] > 0 and 100 * r["correct"] >= 95 * r["accepted"]
        for r in operating_points
        if r["route"] in TRANSFER
    }
    if set(precision) != set(TRANSFER):
        raise ValueError("missing transfer split")
    return {
        "revisits": sum(test[n, "context"]["revisits"] for n in TRANSFER),
        "hits_at_1": top1,
        "recall_at_5_not_lower": top5,
        "precision_target": precision,
        "recommend_operating_point": top1["context"] > top1["radial"]
        and all(top5.values())
        and all(precision.values()),
    }


def report(folder):
    records = rows(folder / "queries.csv")
    summary, op = list(summarize(records)), list(operating(records))
    write(folder / "history.csv", history(records))
    write(folder / "summary.csv", summary)
    write(folder / "operating.csv", op)
    write(folder / "poses.csv", poses(records, rows(folder / "registration.csv")))
    result = decision(summary, op)
    (folder / "decision.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, nargs="?", default=ARCHIVE)
    print(report(p.parse_args().folder))
