"""Verify historical controls, release timing, ablations and the frozen evaluation criteria."""

import argparse
import json
from pathlib import Path

import numpy as np

from slam.adaptive_study import CASES, MODES, POLICIES
from slam.bounded import STEP_M, STEP_RAD
from slam.cross_data import ADAPTIVE_TEST, ALL_FLIGHTS, EVALUATION
from slam.height_front import ARCHIVE as HEIGHT
from slam.robust_report import rows, write

FAILURES = {"nya_01": {(140, 219), (144, 221)}, "sbs_02": {(53, 196), (28, 286), (28, 290), (28, 292)}}


def elapsed(r):
    return float(r["first_z_s"] if r["first_z_s"] != "" else r["duration_s"])


def validate(scores, events):
    table = {(r["name"], r["case"], r["policy"]): r for r in scores}
    if len(scores) != len(table) or set(table) != {
        (n, c, p) for n in EVALUATION for c in CASES for p in POLICIES
    }:
        raise ValueError("missing or duplicate trial")
    for r in scores:
        if not np.isfinite(
            [float(r[k]) for k in ("rmse_m", "p95_m", "duration_s", "max_step_m", "max_step_deg")]
        ).all():
            raise ValueError("non-finite metrics")
        if int(r["scored"]) < 3 or int(r["extra"]) < 0 or bool(int(r["extra"])) != (r["first_z_s"] != ""):
            raise ValueError("inconsistent timing or sample count")
    groups = {(n, c): [] for n in EVALUATION for c in CASES}
    for r in events:
        groups[r["name"], r["case"]].append(r)
    audit = []
    for (name, case), group in groups.items():
        reference = groups[name, "recorded"]
        ids = [(r["i"], r["j"], r["release_s"]) for r in group]
        if ids != [(r["i"], r["j"], r["release_s"]) for r in reference]:
            raise ValueError("profile changed the candidate stream")
        prior = set()
        last_j = -1
        for r in group:
            j = int(r["j"])
            if j <= last_j:
                raise ValueError("event order changed")
            for key in ("xy_peer", "old_peer", "verified_peer"):
                if int(r[key]) != -1 and int(r[key]) not in prior:
                    raise ValueError("invalid supporting event")
            prior.add(j)
            last_j = j
            added = int(r["old_peer"]) >= 0 and int(r["xy_peer"]) < 0 and int(r["accepted"])
            if int(r["extra"]) != added or int(r["inserted"]) != (int(r["xy_peer"]) >= 0 or added):
                raise ValueError("admission mismatch")
            if added and not (
                0 < float(r["gain"]) <= 1
                and 0 < float(r["share"]) < 1
                and float(r["gap_m"]) <= float(r["limit_m"]) + 1e-9 <= 0.13 + 1e-9
            ):
                raise ValueError("invalid adaptive edge")
        new = [r for r in group if int(r["extra"])]
        fixed = [r for r in group if int(r["verified_peer"]) >= 0 and int(r["xy_peer"]) < 0]
        original = [r for r in group if int(r["old_peer"]) >= 0 and int(r["xy_peer"]) < 0]
        branches = {"pair": [], "full": original, "verified": fixed, **dict.fromkeys(MODES, new)}
        for policy, selected in branches.items():
            score = table[name, case, policy]
            if len(selected) != int(score["extra"]) or (
                selected and selected[0]["release_s"] != score["first_z_s"]
            ):
                raise ValueError("extra count or release mismatch")
            if int(score["inserted"]) != len(selected) + sum(int(r["xy_peer"]) >= 0 for r in group):
                raise ValueError("horizontal count changed")
        audit.append(
            {
                "name": name,
                "case": case,
                "events": len(group),
                "fixed": len(fixed),
                "adaptive": len(new),
                "downweighted": sum(float(r["gain"]) < 1 for r in new),
                "first_fixed_s": table[name, case, "verified"]["first_z_s"],
                "first_adaptive_s": table[name, case, "adaptive"]["first_z_s"],
                "mean_share": np.mean([float(r["share"]) for r in new]) if new else "",
                "mean_gain": np.mean([float(r["gain"]) for r in new]) if new else "",
            }
        )
    return table, groups, audit


def verdict(scores, events):
    table, groups, audit = validate(scores, events)
    flights = {}
    for name in EVALUATION:

        def error(case, policy, name=name):
            return float(table[name, case, policy]["rmse_m"])

        adaptive = table[name, "vertical", "adaptive"]
        fixed = table[name, "vertical", "verified"]
        delta = error("vertical", "adaptive") - error("vertical", "verified")
        checks = {
            "recorded_within_1cm": error("recorded", "adaptive") <= error("recorded", "pair") + 0.01,
            "new_upward_factor": int(adaptive["extra"]) > 0,
            "upward_beats_horizontal": error("vertical", "adaptive") < error("vertical", "pair"),
            "step_limits": all(
                float(table[name, c, "adaptive"]["max_step_m"]) <= STEP_M + 1e-9
                and float(table[name, c, "adaptive"]["max_step_deg"]) <= np.degrees(STEP_RAD) + 1e-9
                for c in CASES
            ),
        }
        if name in FAILURES:
            original = {
                (int(r["i"]), int(r["j"])): r
                for r in groups[name, "recorded"]
                if int(r["old_peer"]) >= 0 and int(r["xy_peer"]) < 0
            }
            if set(original) != FAILURES[name]:
                raise ValueError("known recordings or registration changed")
            checks["prevent_original_errors"] = all(not int(r["inserted"]) for r in original.values())
        if name == ADAPTIVE_TEST:
            checks.update(
                upward_within_1cm=delta <= 0.01 + 1e-12, no_later=elapsed(adaptive) <= elapsed(fixed)
            )
        flights[name] = {
            "checks": checks,
            "passed": all(checks.values()),
            "upward_delta_m": round(delta, 9),
            "fixed_s": elapsed(fixed),
            "adaptive_s": elapsed(adaptive),
        }
    wins = sum(flights[n]["upward_delta_m"] < 0 for n in ALL_FLIGHTS)

    def mean(k):
        return sum(flights[n][k] for n in ALL_FLIGHTS) / len(ALL_FLIGHTS)

    dev = (
        all(flights[n]["passed"] for n in ALL_FLIGHTS) and wins >= 3 and mean("adaptive_s") < mean("fixed_s")
    )
    held = flights[ADAPTIVE_TEST]["passed"]
    return {
        "passed": dev and held,
        "development_passed": dev,
        "held_out_passed": held,
        "upward_wins_of_four": wins,
        "mean_fixed_s": mean("fixed_s"),
        "mean_adaptive_s": mean("adaptive_s"),
        "flights": flights,
    }, audit


def controls(scores):
    previous = {(r["name"], r["case"], r["policy"]): r for r in rows(HEIGHT / "scores.csv")}
    count = 0
    for r in scores:
        if r["name"] in ALL_FLIGHTS and r["policy"] not in MODES:
            old = previous[r["name"], r["case"], r["policy"]]
            for key, value in old.items():
                if r[key] != value and (
                    key not in ("rmse_m", "p95_m", "max_step_m", "max_step_deg")
                    or not np.isclose(float(r[key]), float(value), rtol=0, atol=1e-7)
                ):
                    raise ValueError(f"control changed {key} {old}")
            count += 1
    if count != 144:
        raise ValueError("missing control")
    return count


def report(folder):
    scores = rows(folder / "scores.csv")
    decision, audit = verdict(scores, rows(folder / "events.csv"))
    print(controls(scores), "controls match")
    write(folder / "audit.csv", audit)
    (folder / "decision.json").write_text(json.dumps(decision, indent=2, allow_nan=False) + "\n")
    print(decision)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    report(parser.parse_args().folder)
