"""Secondary checks for ceiling saturation and the scale of recorded height errors."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.activation_emission import solve_releases
from slam.adaptive import adjusted
from slam.adaptive_front import ARCHIVE
from slam.adaptive_study import CASES, decisions, inputs
from slam.bounded import bounded
from slam.cross_data import EVALUATION
from slam.cross_study import position_errors
from slam.height_diagnosis import proxy
from slam.height_front import profile
from slam.robust_report import rows, write


def ceiling(case, data, loops, w, votes):
    poses = profile(data, case)
    masks, extra, checks, xy, old, _ = decisions(poses, data["stamps"], loops, w, votes)
    eligible = (old >= 0) & (xy < 0) & np.array([v.reliable for v in votes], bool)
    constant = np.array(
        [
            v.reliable and abs(r["transform"][2] - v.height) <= 0.13 + 1e-12
            for v, r in zip(votes, loops, strict=True)
        ],
        bool,
    )
    capped = eligible & constant
    if np.any(extra & ~capped):
        raise ValueError("adaptive branch exceeded ceiling")
    changed = capped & ~extra
    stats = {
        "eligible": int(sum(eligible)),
        "at_cap": sum(1 for ok, c in zip(eligible, checks, strict=True) if ok and c.threshold == 0.13),
        "extra_at_cap": int(sum(capped)),
        "extra_adaptive": int(sum(extra)),
        "changed_ids": " ".join(str(loops[k]["end"]) for k in np.flatnonzero(changed)),
    }
    return poses, masks["pair"] | capped, capped, checks, stats


def calibration(name, track, data, loops, w, votes):
    """Describe errors for reliable original votes. Reference never enters admission."""
    ref = proxy(track, data["odom"], Rotation.from_quat(data["tilt"]))
    _, _, _, checks, _ = ceiling("recorded", data, loops, w, votes)
    pairs = []
    for r, v, c in zip(loops, votes, checks, strict=True):
        i, j = r["start"], r["end"]
        value = ref[j, 2] - ref[i, 2]
        if not v.reliable or not np.isfinite(value):
            continue
        pairs.append((c.scale, abs(v.height - value)))
    for label, lower, upper in (
        ("all", 0, np.inf),
        ("under_3cm", 0, 0.03),
        ("3_to_5cm", 0.03, 0.05),
        ("5cm_or_more", 0.05, np.inf),
    ):
        selected = [p for p in pairs if lower <= p[0] < upper]
        if not selected:
            continue
        sigma, errors = np.array(selected).T
        yield {
            "name": name,
            "band": label,
            "count": len(selected),
            "median_scale_m": np.median(sigma),
            "median_abs_m": np.median(errors),
            "p90_abs_m": np.percentile(errors, 90),
            "within_one_scale": np.mean(errors <= sigma),
            "within_two_scales": np.mean(errors <= 2 * sigma),
        }


def diagnose(folder, output, names=EVALUATION, workers=3):
    scores = {(r["name"], r["case"]): r for r in rows(output / "scores.csv") if r["policy"] == "adaptive"}
    audit, stats = [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in names:
            track, data, loops, w, votes = inputs(name, folder)
            for case in CASES:
                poses, mask, extra, checks, counts = ceiling(case, data, loops, w, votes[case])
                score = scores[name, case]
                if counts["extra_adaptive"] != int(score["extra"]):
                    raise ValueError("decision mismatch")
                rmse = float(score["rmse_m"])
                constant = rmse
                if counts["changed_ids"]:
                    revised = [
                        replace(c, accepted=True) if chosen else c
                        for c, chosen in zip(checks, extra, strict=True)
                    ]
                    edges, weights = adjusted(loops, w, revised, extra)
                    updates = solve_releases(data, poses, edges, mask, pool, loop_weights=weights)
                    output_poses, _ = bounded(poses, updates)
                    errors = position_errors(name, output_poses, data, track)
                    constant = np.sqrt(np.mean(errors**2))
                audit.append(
                    {"name": name, "case": case, **counts, "fixed_13cm_m": constant, "adaptive_m": rmse}
                )
            stats.extend(calibration(name, track, data, loops, w, votes["recorded"]))
    write(output / "ceiling.csv", audit)
    write(output / "calibration.csv", stats)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    diagnose(args.front, args.output)
