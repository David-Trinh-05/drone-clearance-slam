"""A bounded consistency test and uncertainty-weighted height for vertical-only loops."""

from dataclasses import dataclass

import numpy as np

from slam.height_check import Vote
from slam.observability import SIGMA


@dataclass(frozen=True)
class Check:
    scale: float
    threshold: float
    accepted: bool
    share: float
    mean: float
    gain: float


def assess(vote: Vote, measured_z, wzz):
    """Return a local scale heuristic, mixture mean and relative Z information."""
    if not np.isfinite([measured_z, wzz]).all() or wzz <= 0:
        raise ValueError("invalid ICP input")
    if not vote.reliable:
        return Check(0.0, 0.0, False, 0.0, measured_z, 1.0)
    if (
        not np.isfinite([vote.height, vote.mad, vote.jackknife]).all()
        or min(vote.mad, vote.jackknife) < 0
        or not 1 <= vote.sectors <= 8
    ):
        raise ValueError("invalid vote dispersion")
    # Shared returns invalidate an independent-point standard error. Retain
    # the robust width and a nonzero floor even on exactly level surfaces.
    variance = (
        0.02**2
        + (1.4826 * vote.mad) ** 2
        + vote.jackknife**2
        + (0.05 * vote.runner / vote.support) ** 2
        + (0.04 / vote.sectors) ** 2
    )
    icp = SIGMA[2] ** 2 / wzz
    threshold = min(0.13, 2 * np.sqrt(variance + icp))
    gap = vote.height - measured_z
    share = icp / (variance + icp)
    mean = measured_z + share * gap
    mixture = (1 - share) * icp + share * variance + share * (1 - share) * gap**2
    # Never promote a factor above its original directional information.
    gain = min(1.0, icp / mixture)
    return Check(np.sqrt(variance), threshold, abs(gap) <= threshold + 1e-12, share, mean, gain)


def adjusted(loops, weights, checks, selected, *, blend=True, scale=True):
    """Copy selected factors. Congruence scales cross terms and preserves SPD."""
    result = []
    matrices = weights.copy()
    for k, (loop, check, use) in enumerate(zip(loops, checks, selected, strict=True)):
        if not use:
            result.append(loop)
            continue
        if not check.accepted:
            raise ValueError("cannot update rejected vertical measurement")
        transform = np.array(loop["transform"], dtype=float, copy=True)
        if blend:
            transform[2] = check.mean
        result.append({**loop, "transform": transform})
        if scale:
            root = np.sqrt(check.gain)
            matrices[k, 2, :] *= root
            matrices[k, :, 2] *= root
    return result, matrices
