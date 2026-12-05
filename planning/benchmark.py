"""Paired policy evaluation on analytical warehouse layouts and controlled map errors.

The benchmark scores selected round trips with exact obstacle boxes. It models
perception and registration errors without modelling vehicle dynamics.
"""
import argparse
from dataclasses import dataclass
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from planning.clearance import (
    BODY_SPHERE_RADIUS, Boxes, MISSION_CLEARANCE, VoxelSurface,
    context, correction, fit, measure, sweep,
)

VOXEL = 0.15
MARGINS = np.round(np.arange(0.0, 0.401, 0.025), 3)
SEVERITIES = ("dense", "sparse")
AGES = (0.12, 0.85)


@dataclass
class Candidate:
    travel: float
    estimate: float
    sphere_estimate: float
    reference: float
    support: int
    age: float


def layout(rng):
    """Vary aisle width, the lip protruding into it, and access to the detour."""
    gap = rng.uniform(0.63, 1.20)
    side = rng.choice([-1, 1])
    lower = [[2, gap / 2, 0], [2, -2.5, 0], [-2, -4, -0.5], [-2, 5.0, 0]]
    upper = [[6, 2.2, 2.9], [6, -gap / 2, 2.9], [10, 5.2, 0], [10, 5.25, 3.5]]
    x = rng.uniform(2.25, 5.5)
    displacement = rng.uniform(0.03, 0.22)
    y = sorted([side * gap / 2, side * (gap / 2 - displacement)])
    lip = len(lower)
    lower.append([x, y[0], 0.6])
    upper.append([x + rng.uniform(0.07, 0.28), y[1], 2.4])
    if rng.random() < 0.42:
        # A parked load blocks the candidate detour on selected layouts.
        lower.append([3.3, 2.65, 0])
        upper.append([4.7, 4.55, 2.5])
    return np.array(lower), np.array(upper), lip


def scan_surface(lower, upper):
    """Sample box faces at 7.5 cm pitch before simulating return dropout."""
    samples, owners = [], []
    for i, (lo, hi) in enumerate(zip(lower, upper)):
        for axis in range(3):
            cross = [j for j in range(3) if j != axis]
            spans = [np.linspace(lo[j], hi[j], max(2, int(np.ceil((hi[j] - lo[j]) / 0.075)) + 1))
                     for j in cross]
            uv = np.column_stack([a.ravel() for a in np.meshgrid(*spans)])
            for face in (lo[axis], hi[axis]):
                xyz = np.empty((len(uv), 3))
                xyz[:, cross], xyz[:, axis] = uv, face
                samples.append(xyz)
                owners.extend([i] * len(xyz))
    return np.concatenate(samples), np.array(owners)


def observed_surface(rng, lower, upper, lip, sparse, age):
    # Independent of candidate or policy. Sparse scenes lose returns from the
    # thin lip preferentially. The map can also contain an earlier lip position.
    assumed_lo, assumed_hi = lower.copy(), upper.copy()
    stale = age == AGES[1]
    if stale:
        y_in = 0 if lower[lip, 1] > 0 else 1
        sign = np.sign(lower[lip, 1])
        (assumed_lo if y_in == 0 else assumed_hi)[lip, 1] += sign * rng.uniform(0.0, 0.13)
        assumed_lo[lip, 1], assumed_hi[lip, 1] = sorted((assumed_lo[lip, 1], assumed_hi[lip, 1]))
    points, owner = scan_surface(assumed_lo, assumed_hi)
    keep = np.full(len(points), 0.022 if sparse else 0.72)
    keep[owner == lip] *= 0.15 if sparse else 1
    samples = points[rng.random(len(points)) < keep]
    samples += rng.normal(0, 0.018, samples.shape)
    # A coherent y-registration error changes the apparent distance to one side.
    samples[:, 1] += rng.normal(0, 0.053 if stale else 0.021)
    indices = np.unique(np.floor(samples / VOXEL + 0.5).astype(int), axis=0)
    return VoxelSurface(indices * VOXEL, VOXEL)


def candidate_geometry():
    start, goal = [0, 0, 1.5], [8, 0, 1.5]
    # The return retraces the outbound path with the same yaw and perturbation.
    for waypoints in ([start, goal], [start, [0, 3.6, 1.5], [8, 3.6, 1.5], goal]):
        positions = np.array(waypoints)
        attitude = Rotation.from_euler("z", np.full(len(positions), np.pi / 2)).as_quat()
        distance = 2 * float(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum())
        body, body_pad = sweep(positions, attitude, max_step=0.08)
        sphere, sphere_pad = sweep(positions, attitude, np.zeros((1, 3)), max_step=0.08)
        yield distance, body, body_pad, sphere, sphere_pad


def run_split(seed, count):
    rng = np.random.default_rng(seed)
    candidates = list(candidate_geometry())
    episodes = []
    for layout_id in range(count):
        lower, upper, lip = layout(rng)
        reference = Boxes((lower + upper) / 2, (upper - lower) / 2)
        # Factorial cases share exactly the same mission geometry.
        for severity, age in itertools.product(SEVERITIES, AGES):
            perception = observed_surface(rng, lower, upper, lip, severity == "sparse", age)
            track_error = rng.uniform(-0.035, 0.035)
            observations = []
            for distance, body, body_pad, sphere, sphere_pad in candidates:
                estimated = measure(perception, body, body_pad)
                sphere_estimated = measure(perception, sphere, sphere_pad, np.array([BODY_SPHERE_RADIUS]))
                executed = measure(reference, body + [0, track_error, 0], body_pad)
                observations.append(Candidate(distance, estimated.lower, sphere_estimated.lower,
                                              executed.lower, estimated.support, age))
            episodes.append((layout_id, observations))
    return episodes


def evaluate(episodes, margin_fun, use_sphere=False):
    # Record per-mission results for paired, layout-level resampling.
    results = []
    for _, candidates in episodes:
        selected = next((c for c in candidates
                         if (c.sphere_estimate if use_sphere else c.estimate)
                         - margin_fun(c) >= MISSION_CLEARANCE), None)
        if selected is None:
            results.append((0, 0, 0, 0, 0))
        else:
            results.append((1, selected.reference > 0,
                            selected.reference < MISSION_CLEARANCE,
                            selected.reference <= 0, selected.travel))
    return np.array(results)


def summary(results):
    attempted, completed, violations, collisions, length = results.sum(axis=0)
    n = len(results)
    return dict(missions=n, attempted=int(attempted), completed=int(completed),
                completion=float(completed/n), violations=int(violations),
                violation_rate=float(violations/n), possible_proxy_contacts=int(collisions),
                violation_given_attempt=float(violations/attempted) if attempted else None,
                mean_length_m=float(length/attempted) if attempted else None)


def coverage(episodes, calibrator):
    candidates = [c for _, choices in episodes for c in choices if c.estimate >= MISSION_CLEARANCE]
    return float(np.mean([c.estimate - calibrator(c) <= c.reference for c in candidates]))


def experiment():
    calibration = run_split(54031, 96)
    tuning = run_split(54032, 56)
    test = run_split(54033, 128)
    rows = [(c.support, c.age, c.estimate, c.reference)
            for _, options in calibration for c in options if c.estimate >= MISSION_CLEARANCE]
    models = {key: fit(rows, features=features) for key, features in (
        ("adaptive", ("density", "age")), ("density_only", ("density",)),
        ("age_only", ("age",)), ("pooled", ()),
    )}
    for model in models.values():
        model.update(eligible_calibration_candidates=len(rows),voxel_resolution_m=VOXEL, mission_clearance_m=MISSION_CLEARANCE,
                     domain="analytical box-surface benchmark")
    adaptive = lambda c: correction(models["adaptive"], c.support, c.age)
    adaptive_tuning = summary(evaluate(tuning, adaptive))["completion"]
    # Choose the fixed baseline before seeing the held-out outcomes.
    selected_margin = float(min(MARGINS, key=lambda m:
                                abs(summary(evaluate(tuning, lambda c: m))["completion"] - adaptive_tuning)))
    proposed = evaluate(test, adaptive)
    fixed = evaluate(test, lambda c: selected_margin)
    # Four cases per layout. The confidence interval resamples whole layouts.
    delta = (proposed[:, 2] - fixed[:, 2]).reshape(-1, 4).mean(axis=1)
    bootstrap_rng = np.random.default_rng(54034)
    bootstrap = bootstrap_rng.choice(delta, size=(5000, len(delta)), replace=True).mean(axis=1)
    report = dict(
        split=dict(calibration_layouts=96, tuning_layouts=56, heldout_layouts=128,
                   calibration_seed=54031, tuning_seed=54032, heldout_seed=54033),
        target_clearance_m=MISSION_CLEARANCE,
        fixed_match=dict(margin_m=selected_margin, adaptive_tuning_completion=adaptive_tuning,
                         fixed_tuning_completion=summary(evaluate(tuning, lambda c: selected_margin))["completion"],
                         adaptive_minus_fixed_violation_pp=float(100 * delta.mean()),
                         adaptive_minus_fixed_completion_pp=float(100 * (proposed[:, 1] - fixed[:, 1]).mean()),
                         paired_layout_bootstrap_95_ci_pp=(100 * np.percentile(bootstrap, [2.5, 97.5])).tolist(),
                         **summary(fixed)),
        eligibility=dict(calibration_candidates=len(rows),
                         heldout_candidates=int(sum(c.estimate >= MISSION_CLEARANCE
                                                    for _, options in test for c in options))),
        paired_outcomes=dict(
            differing_completion=int(np.count_nonzero(proposed[:, 1] != fixed[:, 1])),
            differing_violation=int(np.count_nonzero(proposed[:, 2] != fixed[:, 2])),
            differing_travel_length=int(np.count_nonzero(proposed[:, 4] != fixed[:, 4])),
        ),
        eligible_coverage_by_context={
            "/".join(key): dict(
                candidates=len(matching),
                coverage=float(np.mean([c.estimate - adaptive(c) <= c.reference for c in matching])),
            )
            for key in (("dense", "fresh"), ("dense", "stale"), ("sparse", "fresh"), ("sparse", "stale"))
            if (matching := [c for _, options in test for c in options
                              if c.estimate >= MISSION_CLEARANCE and context(c.support, c.age) == key])
        },
        fixed_sweep=[dict(margin_m=float(m), **summary(evaluate(test, lambda c: m))) for m in MARGINS],
        week5_sphere=dict(margin_m=0.04, **summary(evaluate(test, lambda c: 0.04, use_sphere=True))),
        body_fixed_4cm=summary(evaluate(test, lambda c: 0.04)),
        calibrated={key: dict(**summary(evaluate(test, lambda c: correction(model, c.support, c.age))),
                              eligible_lower_bound_coverage=coverage(test, lambda c: correction(model, c.support, c.age)))
                    for key, model in models.items()},
    )
    return report, models["adaptive"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report, calibration = experiment()
    for name, data in (("benchmark.json", report), ("calibration.json", calibration)):
        (args.output / name).write_text(json.dumps(data, indent=2) + "\n")
    print(json.dumps({key: report[key] for key in ("fixed_match", "calibrated")}, indent=2))
